"""sim/battle.py — multi-body battle simulation (Unit 2+)

Two (or more) tops sharing one arena. The stadium is IN the physics model:
the bowl is a paraboloid dish z(r) = r^2 / (2*R_DISH_MM) under a real gravity
vector (the same surface the Godot Arena renders), so orbital motion emerges
from dynamics — tangential speed (launch + tip drive) curved by the dish's
inward pull — instead of a synthetic center-pull velocity field. A top rides
high while its spin (via the tip-drive rolling ceiling) can hold speed, and
spirals into the center pocket as it decays. Riding the slope also tilts the
top: emitted lean composes the wobble with surface-normal alignment.

Per-body velocity is three additive channels, each owned by one force:
  v_imp — collision knockback / wall reflections; floor friction decays it
  v_drv — bit-tip Coulomb drive (rolling ceiling |v_drv| <= |spin|*a_tip)
  v_grv — stadium channel: gravity-slope pull along -e_r, rolling resistance
Contact uses the per-angle r_env contour, not a circle.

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
import time
import argparse
import importlib.util

I_SPIN_REF = 15680.0  # PagodaCalm reference moment of inertia (g*mm^2)
MASS_REF_G = 44.6     # PagodaCalm reference mass (g)
STREAM_INTERVAL_S = 1.0  # min wall-clock seconds between stream_path flushes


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
        self.tip_bite = float(props.get("tip_bite")
                              or _param(params, "TIP_BITE_DEFAULT", 0.3))
        self.vx_drv = 0.0   # tip-drive velocity channel (separate from vx_imp
        self.vy_drv = 0.0   #  so the rolling ceiling never eats knockback)
        self.vx_grv = 0.0   # stadium channel: gravity-slope pull on the dish
        self.vy_grv = 0.0
        self.in_wall_zone = False  # last-substep wall contact (strike = crossing in)

        r_env = r_env_override if r_env_override is not None else props.get("r_env")
        if not r_env:
            raise ValueError(f"body {body_id}: props has no r_env contour")
        self.r_env = [float(v) for v in r_env]
        self.n_env = len(self.r_env)
        self.r_max = max(self.r_env)  # broad-phase reach (contact gate)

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
        self.wobble_phase_accum = self.wobble_phase
        self.t_birth = float(launch.get("t", 0.0))
        self.alive = True
        self.death_t = None
        self.death_cause = None
        self.lean = 0.0
        self.lean_az = 0.0
        self.wobble_amp = None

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


def dish_slope(r, params):
    """dz/dr of the stadium surface at radius r: a flat-centered dish that
    steepens into the outer wall, z'(r) = TAN * (r/R_BOWL)^EXP inside R_BOWL
    (the identical surface Arena.gd renders), then the gentler exit ledge out
    to R_OUT. Flat middle -> slow tops wander the pocket; steep wall -> fast
    tops ride it over a wide speed range; the rim's slope drop is the exit
    ramp a genuinely over-speed top escapes over (ring-out).

    Box stadium: the floor is flat everywhere, so this returns 0 unconditionally
    — which alone zeroes the in-plane gravity pull (step 2c) and the slope-tilt
    component of lean/grip downstream, with no other code path needed."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    if r <= R_BOWL:
        return (_param(params, "BOWL_WALL_SLOPE", 0.9)
                * (r / R_BOWL) ** _param(params, "BOWL_PROFILE_EXP", 3.0))
    return _param(params, "WALL_LEDGE_SLOPE", 0.15)


def dish_height(r, params):
    """z(r) of the stadium surface (integral of dish_slope; PE reference).
    Box stadium: flat floor, height 0 everywhere (see dish_slope)."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    tan_w = _param(params, "BOWL_WALL_SLOPE", 0.9)
    p = _param(params, "BOWL_PROFILE_EXP", 3.0)
    z_rim = tan_w * R_BOWL / (p + 1.0)
    if r <= R_BOWL:
        return z_rim * (r / R_BOWL) ** (p + 1.0)
    return z_rim + (r - R_BOWL) * _param(params, "WALL_LEDGE_SLOPE", 0.15)


def is_out_of_bounds(x, y, params):
    """Shape-generic ring-out test: has this point left the arena entirely?
    Shared by wall_probe() (per-substep wall physics) and the engine-level
    death check, so there is exactly one definition of "out" per shape."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        HX = _param(params, "BOX_HALF_X_MM", 260.0)
        HY = _param(params, "BOX_HALF_Y_MM", 170.0)
        MARGIN = _param(params, "BOX_OUT_MARGIN_MM", 20.0)
        return (abs(x) - HX > MARGIN) or (abs(y) - HY > MARGIN)
    R_OUT = _param(params, "R_OUT_MM", 110.0)
    return math.hypot(x, y) > R_OUT


def wall_probe(b, params):
    """Shape-generic arena-wall probe for one body: returns
    (in_zone, e_x, e_y, depth, out_of_bounds).
      in_zone       - True while the body is inside the wall zone (past the
                      inner boundary, not yet fully out) — strike/spring physics
                      apply
      e_x, e_y      - outward unit normal at the body's position (radial for
                      a bowl, axis-aligned toward the nearest wall for a box)
      depth         - scalar penetration past the inner boundary (analogous to
                      r - R_BOWL), used by the resting spring
      out_of_bounds - True once the body has left the arena entirely (ring-out)

    The strike/rest/spin-scrub physics in simulate_battle() is written once
    against these generalized values — only the geometry differs per shape."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        HX = _param(params, "BOX_HALF_X_MM", 260.0)
        HY = _param(params, "BOX_HALF_Y_MM", 170.0)
        dx, dy = abs(b.x) - HX, abs(b.y) - HY
        if dx >= dy:
            e_x = math.copysign(1.0, b.x) if b.x != 0.0 else 1.0
            e_y, depth = 0.0, dx
        else:
            e_x = 0.0
            e_y, depth = math.copysign(1.0, b.y) if b.y != 0.0 else 1.0, dy
        out = is_out_of_bounds(b.x, b.y, params)
        return (depth > 0.0 and not out), e_x, e_y, depth, out

    r = math.hypot(b.x, b.y)
    R_BOWL = params.R_BOWL_MM
    R_OUT = _param(params, "R_OUT_MM", 110.0)
    if r <= 1e-9:
        return False, 0.0, 0.0, r - R_BOWL, False
    e_x, e_y = b.x / r, b.y / r
    return (R_BOWL < r <= R_OUT), e_x, e_y, (r - R_BOWL), (r > R_OUT)


def contact_tilt_factor(b, r, params):
    """Grip factor in [0,1]: 1.0 when the top's lean tracks the local dish
    surface normal (contact patch loaded evenly, full grip/bite); falls
    toward 0 as lean diverges from the normal (the patch unloads on one
    side and the tip skates instead of digging in). Replaces the old
    constant-normal-force (m*g always) assumption. Uses the SAME
    K_SURF_TILT-scaled reference angle _update_lean composes into b.lean
    (not the raw dish slope) so this stays consistent with — and gated by
    — the same surface-alignment assumption; using the raw slope here would
    leak a radius-correlated signal into spin/drive even when K_SURF_TILT=0."""
    tilt_ref = _param(params, "K_SURF_TILT", 0.85) * math.atan(dish_slope(r, params))
    theta_c = abs(b.lean - tilt_ref)
    return math.cos(min(theta_c, math.pi / 2 - 1e-3))


def normal_force(b, r, params):
    """Contact normal force [g*mm/s^2]: m*g scaled by the tilt grip factor
    above, instead of a bare constant m*g."""
    G = _param(params, "G_MM_S2", 9806.65)
    return b.mass * G * contact_tilt_factor(b, r, params)


def _update_lean(b, params, dt=None):
    """Wobble composed with slope tilt: a top riding the dish partially
    aligns its axis with the local surface normal (tilted toward the
    center), scaled by K_SURF_TILT — the render's 'tilt because the bit
    rides a sloped bowl'. The wobble oscillation leans outward, the slope
    term inward; the emitted lean is their vector sum on the radial axis.
    b.lean feeds the tip contact lever a_tip and the grip factor above, so
    slope tilt also (correctly) costs spin through the Coulomb drain.

    Unlike simulate.py's frozen Unit-1 wobble (a fixed WOBBLE_FREQ_HZ
    ticking against wall-clock time regardless of spin), the oscillation
    rate here is derived from the body's own spin state via an accumulated
    phase (wobble_phase_accum): a fast top rocks faster, a dying top
    settles into a slow, readable wobble instead of ticking at a constant
    rate the whole time. Pass dt to advance the accumulator (per-substep
    calls); omit it to just re-read the current lean for emit/logging
    without advancing time."""
    K_WOBBLE = params.K_WOBBLE
    LEAN_0_RAD = params.LEAN_0_RAD
    FREQ_BASE = _param(params, "WOBBLE_FREQ_BASE_HZ", 1.8)
    K_FREQ_SPIN = _param(params, "K_WOBBLE_FREQ_SPIN", 0.0)

    r = math.hypot(b.x, b.y)
    spin_abs = abs(b.spin)

    wobble_amp = LEAN_0_RAD + K_WOBBLE * max(0.0, 1.0 - spin_abs / b.spin_0) ** 2
    wobble_hz = FREQ_BASE + K_FREQ_SPIN * spin_abs
    if dt is not None:
        b.wobble_phase_accum += 2.0 * math.pi * wobble_hz * dt
    wob = wobble_amp * abs(math.sin(b.wobble_phase_accum))
    b.wobble_amp = wobble_amp

    tilt = _param(params, "K_SURF_TILT", 0.85) * math.atan(dish_slope(r, params))
    net = wob - tilt   # radial axis: + leans outward, - leans inward
    b.lean = abs(net)
    az_out = math.atan2(b.y, b.x) if r > 1e-9 else 0.0
    b.lean_az = az_out if net >= 0.0 else (az_out + math.pi) % (2.0 * math.pi)
    return az_out


def _resolve_contact(b1, b2, t, params, events, contact_budget):
    """Contour-based contact: detect, impulse (ADD to velocity), de-penetrate,
    tangential friction, budgeted spin-steal. Returns surface separation (mm)."""
    E_REST = _param(params, "E_RESTITUTION", 0.55)
    K_LOBE_REST = _param(params, "K_LOBE_REST", 1.2)
    MU = _param(params, "MU_CONTACT", 0.25)
    LAMBDA = _param(params, "LAMBDA_REG_MM_S", 5.0)
    STEAL_EFF = _param(params, "K_STEAL_EFF", 0.8)
    BETA_DEPEN = _param(params, "BETA_DEPEN", 0.4)
    K_LOBE_SPIN = _param(params, "K_LOBE_SPIN", 0.0)
    K_LOBE_SPIN_DRAIN = _param(params, "K_LOBE_SPIN_DRAIN", 0.0)
    LOBE_DRAIN_CAP = _param(params, "LOBE_SPIN_DRAIN_CAP", 0.03)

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
    slope1 = b1.slope_at(ang12)
    slope2 = b2.slope_at(ang12 + math.pi)
    phi1 = math.atan2(slope1, max(r1, 1e-6))
    phi2 = math.atan2(slope2, max(r2, 1e-6))
    phi = 0.5 * (phi1 - phi2)
    cphi, sphi = math.cos(phi), math.sin(phi)
    snx, sny = nx * cphi - ny * sphi, nx * sphi + ny * cphi

    # --- restitution impulse along the surface normal (ADD, never overwrite) ---
    rvx = b2.vx_imp - b1.vx_imp
    rvy = b2.vy_imp - b1.vy_imp
    v_rel_n_com = rvx * snx + rvy * sny
    # Gear-tooth strike: a rotating lobed contour's OWN contact radius grows/
    # shrinks as it sweeps past the contact bearing (rate = -spin*slope, same
    # slope used for phi above) — that motion closes or opens the gap just as
    # real center-of-mass motion does, but was previously invisible to the
    # impulse (spin only fed the tangential slip term below). A circle has
    # slope=0 at every angle, so a smooth top gets nothing extra regardless of
    # RPM; a lobed/spiky top hitting at high spin genuinely lands harder.
    # capped at each body's own rim speed |spin*r| — a material point on a
    # rigid rotating contour physically cannot move faster than that, so a
    # noisy/spiky mesh derivative can't fake an unphysically hard strike
    v1_lobe = max(-abs(b1.spin * r1), min(abs(b1.spin * r1), b1.spin * slope1))
    v2_lobe = max(-abs(b2.spin * r2), min(abs(b2.spin * r2), b2.spin * slope2))
    v_rel_n_lobe = K_LOBE_SPIN * (v1_lobe + v2_lobe)
    v_rel_n = v_rel_n_com + v_rel_n_lobe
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

        # the lobe's contribution converts rotational energy into that extra
        # knockback, so it's paid from spin — but only the faster-spinning
        # body of the pair pays (never flips sign, capped like the
        # wall-strike scrub): the slower body is already on the receiving
        # end of gear-mesh spin-steal below, and its margin there is thin
        # enough that also taxing it here would fight that mechanism. An
        # attacker overpowering a slower target with a hard lobe strike
        # burns its own stamina faster — the receiving body doesn't.
        fast_b, fast_slope = (b1, slope1) if abs(b1.spin) >= abs(b2.spin) else (b2, slope2)
        dspin_lobe = K_LOBE_SPIN_DRAIN * abs(fast_slope) * abs(J) / fast_b.I_spin
        dspin_lobe = min(dspin_lobe, LOBE_DRAIN_CAP * abs(fast_b.spin))
        fast_b.spin -= math.copysign(dspin_lobe, fast_b.spin)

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
    # donor's pre-contact angular momentum for this contact event.
    # Impulse-proportional (2026-07-06): angular impulse = lever * normal
    # impulse J, because torque and normal force integrate over the same
    # contact window — the old time-rate form (K_STEAL per second of overlap)
    # was implicitly calibrated to the artificially long penetrations of
    # coarse 4ms substeps and integrated to ~zero once contact-gated substep
    # refinement resolved encounters at their real (sub-ms) duration. ---
    key = frozenset((b1.id, b2.id))
    fast, slow = (b1, b2) if abs(b1.spin) >= abs(b2.spin) else (b2, b1)
    if key not in contact_budget:
        contact_budget[key] = {"donor": fast.id, "L_pre": fast.I_spin * abs(fast.spin),
                               "transferred": 0.0}
    budget = contact_budget[key]
    dL = 0.0
    if J > 0.0 and budget["donor"] == fast.id and abs(fast.spin) > abs(slow.spin):
        dL = _param(params, "K_STEAL_LEVER_MM", 0.2) * J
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


def _arena_dict(params):
    """Stadium geometry as consumed by Godot's Arena/Playback — factored out
    so the stream_path header (written before the run finishes) and the final
    traj["arena"] can never drift apart."""
    return {"shape": _param(params, "STADIUM_SHAPE", "bowl"),
            "R_bowl_mm": params.R_BOWL_MM, "R_out_mm": _param(params, "R_OUT_MM", 110.0),
            "bowl_wall_slope": _param(params, "BOWL_WALL_SLOPE", 0.9),
            "bowl_profile_exp": _param(params, "BOWL_PROFILE_EXP", 3.0),
            "wall_ledge_slope": _param(params, "WALL_LEDGE_SLOPE", 0.15),
            "box_half_x_mm": _param(params, "BOX_HALF_X_MM", 260.0),
            "box_half_y_mm": _param(params, "BOX_HALF_Y_MM", 170.0),
            "box_out_margin_mm": _param(params, "BOX_OUT_MARGIN_MM", 20.0)}


def simulate_battle(body_specs, params, t_max=None, out_path=None, t_start=0.0,
                    stream_path=None, stream_interval_s=STREAM_INTERVAL_S):
    """Simulate a multi-body segment.

    body_specs: list of {"id", "props", "launch": {t,x,y,vx,vy,spin_rpm,spin_dir,...},
                          optional "r_env_override"}
    Bodies whose launch t is after t_start inject mid-segment (design brief §7).
    Returns the trajectory dict (schema v2).

    stream_path, if given, gets an NDJSON side-channel of the trajectory as it
    is computed (a "stream_header" line, then one "batch" line of new steps/
    collisions/wall_strikes per flush at most every stream_interval_s wall-
    clock seconds, then a "done" line) — so a renderer can start drawing a
    match/solo run before this call returns. Pure side effect: a bad path
    degrades to no streaming rather than raising, and the returned trajectory
    is identical with or without it.
    """
    DT = params.DT
    DT_SUB = _param(params, "DT_SUB", 0.004)
    n_sub_base = max(1, int(round(DT / DT_SUB)))
    # Contact-gated substep refinement (2026-07-06, the RPM-ceiling fix): a
    # frame where any live pair could touch runs at a spin-resolving substep
    # (rotation per substep <= CONTACT_ROT_MAX_DEG), so collision outcomes
    # converge at ANY launch rpm instead of aliasing across the contour above
    # ~4000 rpm. Frames with no possible contact — including every single-body
    # sim, so the live launch preview's latency budget is untouched — keep the
    # coarse base substep. Gating is purely state-dependent (positions,
    # velocities, spin), so replay determinism is preserved.
    ROT_CAP_RAD = math.radians(_param(params, "CONTACT_ROT_MAX_DEG", 2.0))
    N_SUB_CONTACT_MAX = int(_param(params, "N_SUB_CONTACT_MAX", 2400))
    GATE_MARGIN_MM = _param(params, "CONTACT_GATE_MARGIN_MM", 10.0)
    n_sub = n_sub_base
    dt_sub = DT / n_sub
    params.DT_SUB = dt_sub

    T_MAX = t_max if t_max is not None else params.T_MAX
    # Decay split (battle.py only): the Coulomb tip term carries most of the
    # spin decay; K_DRAG_RESID is the residual quadratic (aero) remainder.
    # simulate.py keeps the original single K_DRAG law (frozen Unit-1 gate).
    K_DRAG_RESID = _param(params, "K_DRAG_RESID", params.K_DRAG)
    K_TIP_TORQUE = _param(params, "K_TIP_TORQUE", 0.6)
    K_TIP_DRIVE = _param(params, "K_TIP_DRIVE", 4.0)
    K_TIP_BITE = _param(params, "K_TIP_BITE", 0.15)
    K_TIP_DAMP = _param(params, "K_TIP_DAMP", 1.0)
    TIP_BIAS = _param(params, "TIP_DRIVE_BIAS_RAD", 0.25)
    G = _param(params, "G_MM_S2", 9806.65)
    LEAN_0 = params.LEAN_0_RAD
    K_IMP_DAMP = _param(params, "K_IMP_DAMP", 1.5)
    K_WALL = _param(params, "K_WALL", 400.0)
    K_SURF_TILT_P = _param(params, "K_SURF_TILT", 0.85)
    LEAN_TOPPLE = _param(params, "LEAN_TOPPLE_RAD", 0.65)
    SPIN_TOPPLE = params.SPIN_TOPPLE_RPM * 2.0 * math.pi / 60.0

    bodies = [Body(s["id"], s["props"], s.get("launch", {}), params,
                   r_env_override=s.get("r_env_override")) for s in body_specs]

    steps = []
    events = []
    wall_strikes = []

    stream_state = {"f": None, "last_flush": None,
                    "n_steps": 0, "n_events": 0, "n_ws": 0}
    if stream_path is not None:
        try:
            f = open(stream_path, "w")
            f.write(json.dumps({"kind": "stream_header", "t_start": t_start,
                                "dt": DT, "arena": _arena_dict(params)}) + "\n")
            f.flush()  # visible to a same-machine reader immediately; no
                       # fsync — this is a scratch file, not durable state
            stream_state["f"] = f
            stream_state["last_flush"] = time.monotonic()
        except OSError as e:
            print(f"battle: stream_path disabled ({e})", file=sys.stderr)

    def _stream_flush(force=False):
        f = stream_state["f"]
        if f is None:
            return
        now = time.monotonic()
        if not force and now - stream_state["last_flush"] < stream_interval_s:
            return
        batch_steps = steps[stream_state["n_steps"]:]
        batch_events = events[stream_state["n_events"]:]
        batch_ws = wall_strikes[stream_state["n_ws"]:]
        if batch_steps or batch_events or batch_ws:
            try:
                f.write(json.dumps({"kind": "batch", "steps": batch_steps,
                                    "collisions": batch_events,
                                    "wall_strikes": batch_ws}) + "\n")
                f.flush()
            except OSError as e:
                print(f"battle: stream write failed, disabling ({e})", file=sys.stderr)
                stream_state["f"] = None
                return
        stream_state["n_steps"] = len(steps)
        stream_state["n_events"] = len(events)
        stream_state["n_ws"] = len(wall_strikes)
        stream_state["last_flush"] = now

    contact_budget = {}
    K_GRV_DAMP = _param(params, "K_GRV_DAMP", 0.35)
    imp_decay = math.exp(-K_IMP_DAMP * dt_sub)
    drv_decay = math.exp(-K_TIP_DAMP * dt_sub)
    grv_decay = math.exp(-K_GRV_DAMP * dt_sub)

    def frame_n_sub(live):
        """Substeps for this frame: coarse unless some live pair could touch
        within the frame (surface gap < margin + combined travel), then enough
        that no body rotates more than ROT_CAP_RAD per substep."""
        gated = False
        for i in range(len(live)):
            for j in range(i + 1, len(live)):
                b1, b2 = live[i], live[j]
                d = math.hypot(b2.x - b1.x, b2.y - b1.y)
                v1 = math.hypot(b1.vx_imp + b1.vx_drv + b1.vx_grv,
                                b1.vy_imp + b1.vy_drv + b1.vy_grv)
                v2 = math.hypot(b2.vx_imp + b2.vx_drv + b2.vx_grv,
                                b2.vy_imp + b2.vy_drv + b2.vy_grv)
                if d - (b1.r_max + b2.r_max) < GATE_MARGIN_MM + (v1 + v2) * DT:
                    gated = True
                    break
            if gated:
                break
        if not gated:
            return n_sub_base
        spin_max = max(abs(b.spin) for b in live)
        n_fine = int(math.ceil(DT * spin_max / ROT_CAP_RAD)) if spin_max > 0 else 1
        return max(n_sub_base, min(n_fine, N_SUB_CONTACT_MAX))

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
            if b.alive:
                _update_lean(b, params)
            steps.append({
                "t": round(t, 4),
                "body_id": b.id,
                "x": round(b.x, 4), "y": round(b.y, 4),
                "vx": round(b.vx_imp + b.vx_drv + b.vx_grv, 4),
                "vy": round(b.vy_imp + b.vy_drv + b.vy_grv, 4),
                "vdx": round(b.vx_drv, 4), "vdy": round(b.vy_drv, 4),
                "vgx": round(b.vx_grv, 4), "vgy": round(b.vy_grv, 4),
                "spin": round(b.spin, 4),
                "rot": round(b.rot % (2.0 * math.pi), 5),
                "lean": round(b.lean, 6),
                "lean_az": round(b.lean_az, 5),
                "alive": b.alive,
            })
        _stream_flush(force=(istep == n_steps))
        if istep == n_steps:
            break

        new_n_sub = frame_n_sub([b for b in active if b.alive])
        if new_n_sub != n_sub:
            n_sub = new_n_sub
            dt_sub = DT / n_sub
            params.DT_SUB = dt_sub  # _resolve_contact's steal budget reads this
            imp_decay = math.exp(-K_IMP_DAMP * dt_sub)
            drv_decay = math.exp(-K_TIP_DAMP * dt_sub)
            grv_decay = math.exp(-K_GRV_DAMP * dt_sub)

        for _ in range(n_sub):
            live = [b for b in active if b.alive]
            for b in live:
                # 0. contact grip: r0 is the pre-move position this substep,
                #    shared by the tilt-dependent normal force below (tip
                #    torque, drive accel, and the new bite term all use the
                #    SAME grip factor so a top that's fighting the slope
                #    loses traction everywhere at once, not just partially)
                r0 = math.hypot(b.x, b.y)
                grip = contact_tilt_factor(b, r0, params)

                # 1. spin decay: residual quadratic (aero, per-body m/I scale)
                #    + Coulomb tip friction tau/I (the drain side of the tip
                #    drive; unthrottled — a real tip always slips at the spin
                #    term). a_tip uses last substep's lean (deterministic,
                #    one-substep lag). Normal force is tilt-scaled (grip),
                #    not the old constant m*g. The bite/climb term below adds
                #    its own drain (alpha_bite) — it's a second Coulomb force
                #    at the same contact point doing real work (radial climb
                #    against gravity), so it must be paid from spin too, or
                #    the stadium becomes a free energy source. Drain never
                #    flips the spin sign.
                a_tip_lever = a_tip_of(b)
                alpha_tip = K_TIP_TORQUE * b.mu_tip * grip * b.mass * G * a_tip_lever / b.I_spin
                alpha_bite = (K_TIP_BITE * b.tip_bite * grip * K_SURF_TILT_P
                              * b.mu_tip * b.mass * G * a_tip_lever / b.I_spin)
                dsp = (K_DRAG_RESID * b.k_drag_scale * b.spin * abs(b.spin)
                       + math.copysign(alpha_tip + alpha_bite, b.spin)) * dt_sub
                b.spin = 0.0 if abs(dsp) >= abs(b.spin) else b.spin - dsp

                # 2. lean update (wobble + slope tilt) for this substep;
                #    az_out is the outward radial azimuth at b's position
                az_out = _update_lean(b, params, dt=dt_sub)

                # 2b. bit-tip drive: friction at the contact point (offset
                #     a_tip from the axis, on the down-slope side) opposes
                #     tip slip omega x r — the tip rolls on the dish, driving
                #     the top tangentially (s*(sin az, -cos az): CW travel
                #     for CCW spin) with a small outward bias, fading to zero
                #     at the rolling ceiling |v_drv| = |spin|*a_tip (pure
                #     rolling: no slip, no force). This is what keeps a
                #     healthy top travelling instead of parking after launch.
                # Coulomb-bounded drive accel: friction acceleration is
                # mu*G scaled by a saturating contact-geometry factor
                # (a_tip/(a_tip+SAT) < 1) — bigger/grippier tips push harder,
                # but never quadratically (a 4mm flat must not catapult the
                # top over the rim), and force never exceeds the friction
                # cone. Mass cancels in friction accel; m/I stays in the
                # DRAIN, where inertia belongs.
                a_tip = a_tip_of(b)
                sat = a_tip / (a_tip + _param(params, "TIP_SAT_MM", 2.0))
                a_cmd = K_TIP_DRIVE * b.mu_tip * grip * G * sat
                s = 1.0 if b.spin >= 0 else -1.0
                edx, edy = s * math.sin(az_out), -s * math.cos(az_out)
                cb, sbi = math.cos(TIP_BIAS), math.sin(TIP_BIAS)
                ex = cb * edx + sbi * math.cos(az_out)
                ey = cb * edy + sbi * math.sin(az_out)
                v_roll = abs(b.spin) * a_tip
                # throttle on the TOTAL velocity along the roll direction:
                # when the top already travels at rolling speed the contact
                # point isn't slipping and the tip pushes nothing (otherwise
                # gravity-carried speed would let the drive pump forever)
                v_d = ((b.vx_imp + b.vx_drv + b.vx_grv) * ex
                       + (b.vy_imp + b.vy_drv + b.vy_grv) * ey)
                a_eff = a_cmd * min(max(1.0 - v_d / max(v_roll, 1e-9), 0.0), 1.0)

                # 2b-ii. bite: a gripping tip (tip_bite) pushes a Coulomb-
                # bounded fraction of the same contact force along the
                # RADIAL (up-slope) direction too, not just tangentially —
                # the missing "tooth" that lets spin carry a top up the
                # wall instead of only drifting sideways. This only makes
                # physical sense when the tip's lean is actually coupled to
                # the real slope (same K_SURF_TILT alignment fraction grip
                # is built from) — without that coupling there's no real
                # "up-slope" direction for bite to climb, so scale by the
                # SAME factor (not just the grip magnitude) or a wobble-only
                # top would still get an ungated outward push. Folded into
                # the same rolling-ceiling clamp below so it can't pump
                # energy past the no-slip bound.
                if r0 > 1e-9:
                    e_rx, e_ry = b.x / r0, b.y / r0
                else:
                    e_rx = e_ry = 0.0
                a_bite = K_TIP_BITE * b.tip_bite * grip * K_SURF_TILT_P * G * sat

                b.vx_drv = (b.vx_drv + (a_eff * ex + a_bite * e_rx) * dt_sub) * drv_decay
                b.vy_drv = (b.vy_drv + (a_eff * ey + a_bite * e_ry) * dt_sub) * drv_decay
                v_mag = math.hypot(b.vx_drv, b.vy_drv)
                if v_mag > v_roll:  # hard ceiling (exactly gateable)
                    scale = v_roll / v_mag
                    b.vx_drv *= scale
                    b.vy_drv *= scale

                # 2c. stadium: gravity's in-plane pull on the dish surface,
                #     a_g = -G * z'/(1+z'^2) along e_r (the horizontal
                #     projection of the along-slope component — correct on
                #     the steep outer dish, ~ -G*z' when shallow). This is
                #     what curves tangential speed into an orbit: a body
                #     circling where v_tan^2/r = a_g stays; faster rides
                #     higher, and as spin (via the rolling ceiling) decays
                #     it spirals into the center pocket. Rolling resistance
                #     damps the channel so radial surges settle.
                r = math.hypot(b.x, b.y)
                if r > 1e-9:
                    zp = dish_slope(r, params)
                    a_g = -G * zp / (1.0 + zp * zp)
                    b.vx_grv += a_g * (b.x / r) * dt_sub
                    b.vy_grv += a_g * (b.y / r) * dt_sub
                b.vx_grv *= grv_decay
                b.vy_grv *= grv_decay

                # 2d. all three channels -> position
                b.x += (b.vx_imp + b.vx_drv + b.vx_grv) * dt_sub
                b.y += (b.vy_imp + b.vy_drv + b.vy_grv) * dt_sub

                # 3. impulse velocity decays (floor friction)
                b.vx_imp *= imp_decay
                b.vy_imp *= imp_decay

                # 4. arena wall (shape-generic via wall_probe: bowl = radial,
                #    box = nearest axis-aligned wall). A body CROSSING into
                #    the wall zone with real outward speed takes an inelastic
                #    reflection along the wall normal (recoil: energy lost,
                #    direction reversed) + a budgeted spin scrub — a hard
                #    rim/wall strike is no longer a lossless slide. Slow
                #    contact rests on the soft spring (rolling along the
                #    wall), and hits above WALL_CLIMB skip the reflection so
                #    knockback can still climb out and ring-out (Unit 3
                #    semantics unchanged). Applies only inside the arena
                #    boundary: past it the body has left and must not be
                #    shoved back in.
                in_zone, e_rx, e_ry, depth, out_of_bounds = wall_probe(b, params)
                if in_zone:
                    v_r = ((b.vx_imp + b.vx_drv + b.vx_grv) * e_rx
                           + (b.vy_imp + b.vy_drv + b.vy_grv) * e_ry)
                    W_E = _param(params, "WALL_RESTITUTION", 0.45)
                    if (not b.in_wall_zone
                            and _param(params, "WALL_STRIKE_MIN_MM_S", 20.0)
                            <= v_r <= _param(params, "WALL_CLIMB_MM_S", 300.0)):
                        # strike: the drive's and stadium channel's radial
                        # parts die against the wall; the reflected radial
                        # momentum rides the impulse channel (combined
                        # radial velocity -> -e * v_r)
                        vdr = b.vx_drv * e_rx + b.vy_drv * e_ry
                        b.vx_drv -= vdr * e_rx
                        b.vy_drv -= vdr * e_ry
                        vgr = b.vx_grv * e_rx + b.vy_grv * e_ry
                        b.vx_grv -= vgr * e_rx
                        b.vy_grv -= vgr * e_ry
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
                        a_wall = K_WALL * depth
                        b.vx_imp -= a_wall * e_rx * dt_sub
                        b.vy_imp -= a_wall * e_ry * dt_sub
                    b.in_wall_zone = True
                elif out_of_bounds:
                    # ring-out: geometry alone (left the arena), Unit 3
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

    params.DT_SUB = DT / n_sub_base  # record the configured base, not the last frame's gate

    if stream_state["f"] is not None:
        try:
            stream_state["f"].write(json.dumps({"kind": "done"}) + "\n")
            stream_state["f"].flush()
            stream_state["f"].close()
        except OSError:
            pass

    traj = {
        "schema": 2,
        "t_start": t_start,
        "dt": DT,
        "arena": _arena_dict(params),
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
    """Head-on approach: two tops launched at opposite sides, pushed inward.
    (160 mm/s launch: with the stadium in the model the dish accelerates the
    approach downhill, so the canonical collision lands mid-pocket at a
    realistic closing speed.)"""
    return {
        "t_max": 20.0,
        "launches": [
            {"id": "A", "t": 0.0, "x": -40.0, "y": 0.0, "vx": 160.0, "vy": 0.0,
             "spin_rpm": 3000.0, "spin_dir": 1.0},
            {"id": "B", "t": 0.0, "x": 40.0, "y": 0.0, "vx": -160.0, "vy": 0.0,
             "spin_rpm": 2400.0, "spin_dir": 1.0},
        ],
    }


def main():
    parser = argparse.ArgumentParser(description="Multi-body battle simulation")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    parser.add_argument("--params", default="sim/params.py")
    parser.add_argument("--tuning", default=None,
                        help="tuning config JSON overriding params constants "
                             "(catalog: python sim/tuning.py --spec)")
    parser.add_argument("--scenario", default=None, help="scenario JSON path")
    parser.add_argument("--out", default="battle.json")
    args = parser.parse_args()

    params = load_params(args.params)
    if args.tuning:
        tuning = load_params(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                          "tuning.py"))
        applied = tuning.apply_tuning(params, tuning.load_tuning_file(args.tuning))
        print(f"tuning: {len(applied)} overrides from {args.tuning}")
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
