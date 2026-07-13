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
import hashlib
import argparse
import importlib.util

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rigidbody as rb

I_SPIN_REF = 15680.0  # PagodaCalm reference moment of inertia (g*mm^2)
MASS_REF_G = 44.6     # PagodaCalm reference mass (g)
STREAM_INTERVAL_S = 1.0  # min wall-clock seconds between stream_path flushes

# Per-tip-type drive-saturation offset (see a_tip_of's caller in
# simulate_battle): a code-level constant, deliberately NOT a params.py/
# tuning-surface scalar (score_tuning.py's catalog only accepts (int,
# float, str) constants; a dict is a design choice, not a continuous
# dial). Point/ball share the SAME mu_tip (0.11, analyze.py's MU_TIP_MAP)
# but should behave differently: a ball's rounded contact patch rides more
# forgivingly under lean than a point's near-singular one, even at similar
# native a_tip. flat/rubber/unknown fall back to the global TIP_SAT_MM
# (unaffected by this dict at all).
#
# sat = a_tip/(a_tip+SAT_MM) is a HALF-SATURATION curve: a LARGER SAT_MM
# makes any given a_tip look SMALLER relative to it, so sat stays LOW —
# i.e. a bigger SAT_MM number SUPPRESSES drive, it doesn't relax it. (Easy
# to get backwards — verified numerically before landing: at a_tip=0.4mm,
# SAT_MM=6.0 gives sat=0.012 vs the SAT_MM=2.0 default's sat=0.057, a real
# suppression; SAT_MM=0.6 would have given sat=0.231, the WRONG direction.)
TIP_SAT_MM_BY_TYPE = {
    "point": 6.0,  # needle/spike/sharp: a MUCH larger half-saturation than
                   # the 2.0 default keeps its tiny native a_tip (~0.4mm)
                   # far below the curve's knee — combined with
                   # TIP_SAT_EXP below, this is what makes a true point
                   # tip mostly anchor instead of skating sideways
    "ball": 1.0,   # smaller than default: a ball's rounded, more-forgiving
                   # patch saturates EASIER at a given a_tip — same
                   # mu_tip as point, distinctly more mobile feel
}

# Quake-event drain safety cap (Phase 3, 2026-07-13): max |spin| fraction
# one quake event can drain, same convention as the existing
# LOBE_SPIN_DRAIN_CAP/WALL_SCRUB_CAP per-event caps in params.py — kept as
# a module-level battle.py constant (not params.py) since it's a safety
# bound, not a feel dial. Module-level (not a simulate_battle-local) so
# score_quake.py's self-test can monkey-patch it, matching TIP_SAT_MM_BY_
# TYPE's precedent above.
QUAKE_DRAIN_CAP_FRAC = 0.05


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
        # Full principal-inertia triple (ascending) for the rigid-body engine.
        # Fallback ratios for props dicts predating the Phase-0 tensor export
        # (synthetic/hermetic test fixtures) — near-axisymmetric, in the same
        # ballpark as the real Tier-0 references' measured I_mid/I_spin ratio.
        I_mid = float(props.get("I_mid") or self.I_spin * 0.6)
        I_tilt = float(props.get("I_tilt") or self.I_spin * 0.55)
        self.I_diag = (I_tilt, I_mid, self.I_spin)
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
        # Bit-tip TYPE (point/flat/ball/rubber/quake/unknown) — previously
        # measured by analyze.py and computed all the way through to
        # props["bit_tip"], but never actually read here: only the derived
        # mu_tip scalar reached the physics, so e.g. point and ball (same
        # mu_tip=0.11) were numerically indistinguishable beyond whatever
        # their raw tip_r_flat/tip_r_curv happened to be. Feeds the
        # per-type drive-saturation offset below (TIP_SAT_MM_BY_TYPE) and
        # the quake-bit gate.
        self.tip_type = str(props.get("bit_tip") or "unknown")
        self.vx_drv = 0.0   # tip-drive velocity channel (separate from vx_imp
        self.vy_drv = 0.0   #  so the rolling ceiling never eats knockback)
        self.vx_grv = 0.0   # stadium channel: gravity-slope pull on the dish
        self.vy_grv = 0.0
        self.in_wall_zone = False  # last-substep wall contact (strike = crossing in)
        # Vertical (airtime) state: z is height LOCAL-RELATIVE to the dish
        # surface at the body's current (x,y) — world render height is
        # dish_height(r)+z — so "grounded" is always just z<=0 regardless of
        # where on the dish the body sits, reusing dish_slope/contact_tilt_
        # factor/grip's existing surface-relative convention rather than a
        # second, incompatible one. z stays exactly 0.0 while airborne=False
        # (grounded bodies never touch these fields); a collision/wall-
        # strike vertical kick sets vz>0 and airborne=True, and the substep
        # loop's ballistic integration (step 0a, must run before grip/torque
        # — see simulate_battle) owns z/vz from then until landing.
        self.z = 0.0
        self.vz = 0.0
        self.airborne = False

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
        self.t_birth = float(launch.get("t", 0.0))
        self.alive = True
        self.death_t = None
        self.death_cause = None
        # Rigid-body rotational state — replaces the old wobble-phase
        # oscillator entirely. q: body->world orientation quaternion, seeded
        # upright (analyze.py's assembly convention already aligns the max-
        # moment/spin axis close to +Z). omega_body: angular velocity in the
        # BODY (principal-inertia) frame, seeded as pure spin about the
        # nominal axis, matching self.spin's initial value. b.lean/b.lean_az/
        # b.spin below are kept as DERIVED mirrors of (q, omega_body),
        # resynced every substep by _sync_derived_pose() — NOT a temporary
        # shim slated for removal: gear-mesh spin-steal, lobe-drain, and
        # wall-scrub all legitimately model their effect as a direct
        # Z-axis (spin) angular-momentum adjustment (a real, hand-tuned
        # mechanism in its own right, not an approximation of something
        # more correct), and the substep loop's write-back
        # (`b.omega_body[2] = b.spin`, right before each rotational
        # integration) folds those writes back into the authoritative state
        # with no loss. Collision and wall contact ALSO apply genuine
        # transverse (off-axis) torque directly to omega_body — see
        # _resolve_contact and the wall-strike block — so this is a stable,
        # permanent split (Z-axis: scalar convenience API; transverse:
        # vector API), not a staging area for a future full cutover.
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.omega_body = np.array([0.0, 0.0, self.spin])
        self.lean = 0.0
        self.lean_az = 0.0

    def r_at(self, world_angle):
        """Contact radius toward a world-frame direction: project the query
        direction into the body's own principal-inertia frame via the
        current orientation quaternion, so the lookup accounts for both spin
        phase AND lean (a lopsided contour tilts along with the body) —
        generalizes the old rot-only lookup, which implicitly assumed
        lean=0 for contact-geometry purposes even though lean was already
        nonzero elsewhere."""
        i = self._contour_bin(world_angle)
        return self.r_env[i]

    def slope_at(self, world_angle):
        """d(r)/d(theta) at the contact angle (central difference, body frame)."""
        i = self._contour_bin(world_angle)
        dtheta = 2.0 * math.pi / self.n_env
        return (self.r_env[(i + 1) % self.n_env] - self.r_env[(i - 1) % self.n_env]) / (2.0 * dtheta)

    def _contour_bin(self, world_angle):
        d_body = rb.quat_rotate_vector_inv(
            self.q, np.array([math.cos(world_angle), math.sin(world_angle), 0.0]))
        a = math.atan2(d_body[1], d_body[0]) % (2.0 * math.pi)
        return int(a / (2.0 * math.pi) * self.n_env) % self.n_env


def _quake_salt(body_id, suffix=""):
    """A per-body (and optionally per-purpose) stable [0,1) salt — MUST use a
    stable hash (hashlib), NOT Python's builtin hash(), which is process-
    salted for strings unless PYTHONHASHSEED is fixed. Feeds _quake_phase/
    _quake_direction below; suffix keeps the trigger-decision salt and the
    direction salt from being the same value (else direction would always
    correlate with how close to firing the trigger was, biasing it)."""
    digest = hashlib.md5((body_id + suffix).encode()).hexdigest()[:8]
    return (int(digest, 16) % 104729) / 104729.0


def _quake_phase(b, t):
    """Deterministic pseudo-random [0,1) trigger value for the quake bit —
    a closed-form function of already-reproducible simulation state (b.rot,
    frame time t, a per-body stable-hash salt), NOT a stateful RNG. Avoids
    any reseeding fragility against frame_n_sub's already-variable substep
    count, and trajectory replay determinism (this codebase's hard
    requirement — score_match.py's crit4) falls out for free since it's
    just a hash of numbers already in the trajectory. Computed ONCE per
    emitted DT-frame by the caller (simulate_battle), never per-substep —
    see the trigger call site's comment for why."""
    salt = _quake_salt(b.id)
    x = math.sin(b.rot * 37.13 + t * 61.7 + salt * 977.0) * 43758.5453
    return x - math.floor(x)


def _quake_direction(b, t):
    """A second, independent deterministic pseudo-random value (different
    salt AND different frequency multipliers than _quake_phase) mapped to
    an angle — the lateral "stumble" direction for a triggered hop. Must be
    independent of _quake_phase's own value, or the stumble direction would
    correlate with how close to threshold the trigger was."""
    salt = _quake_salt(b.id, "_dir")
    x = math.sin(b.rot * 53.87 + t * 41.3 + salt * 613.0) * 12543.789
    frac = x - math.floor(x)
    return frac * 2.0 * math.pi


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
        if dx > 0.0 and dy > 0.0:
            # Corner region: past BOTH walls at once. Treat it like a
            # rounded corner post — Euclidean distance from the corner
            # point, normal pointing diagonally away from it — instead of
            # picking one axis. A hard single-axis pick here (the old
            # dx>=dy branch below) made a top wedged in a corner oscillate
            # between X-only and Y-only micro-strikes each substep
            # (whichever of dx/dy was marginally larger that instant),
            # never accumulating a clean escape impulse: it just sat there
            # bleeding energy to alternating bounces instead of recoiling
            # out along the diagonal a real corner would push it.
            cx = math.copysign(HX, b.x) if b.x != 0.0 else HX
            cy = math.copysign(HY, b.y) if b.y != 0.0 else HY
            ex_raw, ey_raw = b.x - cx, b.y - cy
            depth = math.hypot(ex_raw, ey_raw)
            if depth > 1e-9:
                e_x, e_y = ex_raw / depth, ey_raw / depth
            else:
                e_x, e_y = 1.0, 0.0
        elif dx >= dy:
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
    constant-normal-force (m*g always) assumption. b.lean is now the real
    orientation angle from the rigid-body engine (see _rotational_torque),
    not a composed wobble+tilt heuristic — this still compares it against
    the SAME K_SURF_TILT-scaled slope reference angle (not the raw dish
    slope) so a top genuinely misaligned with the local surface loses grip;
    using the raw slope here would
    leak a radius-correlated signal into spin/drive even when K_SURF_TILT=0."""
    tilt_ref = _param(params, "K_SURF_TILT", 0.85) * math.atan(dish_slope(r, params))
    theta_c = abs(b.lean - tilt_ref)
    return math.cos(min(theta_c, math.pi / 2 - 1e-3))


def normal_force(b, r, params):
    """Contact normal force [g*mm/s^2]: m*g scaled by the tilt grip factor
    above, instead of a bare constant m*g."""
    G = _param(params, "G_MM_S2", 9806.65)
    return b.mass * G * contact_tilt_factor(b, r, params)


def _sync_derived_pose(b):
    """Recompute the scalar convenience mirrors (lean, lean_az, spin) from
    the real rotational state (q, omega_body) — called once per substep
    after the rigid-body integration below. Collision/wall/drive code reads
    these directly, and (for spin only) writes them back via the Z-axis
    angular-momentum mechanisms (spin-steal, lobe-drain, wall-scrub) that
    are a permanent part of the design, not a migration in progress — see
    Body.__init__'s docstring. JSON emission also emits these fields
    (additively, alongside q/omega_body) until Phase 2's Godot cutover
    switches the renderer from scalar lean/spin to consuming the
    orientation quaternion directly."""
    axis_world = rb.quat_rotate_vector(b.q, np.array([0.0, 0.0, 1.0]))
    b.lean = math.acos(max(-1.0, min(1.0, axis_world[2])))
    ax, ay = axis_world[0], axis_world[1]
    b.lean_az = math.atan2(ay, ax) if math.hypot(ax, ay) > 1e-9 else 0.0
    b.spin = float(b.omega_body[2])


def _contact_point_body(q, b, params):
    """Body-frame vector from COM to the tip's ground-contact point, derived
    from orientation + tip geometry — generalizes a_tip_of()'s scalar lever
    arm to a full 3D point for torque calculation. Not a mesh-collision
    solve: single contact point, tip-only (matches a_tip_of's existing flat/
    curved-tip model), so a topple still just terminates the trajectory
    rather than modeling multi-point post-topple tumbling.

    q is a scalar (w,x,y,z) tuple and the return is a scalar (x,y,z) tuple,
    not numpy — this is called up to 4x per RK4 substep (via
    _rotational_torque below), tens of thousands of times per battle, and
    numpy's per-call dispatch overhead dominates at this array size (see
    rigidbody.py's scalar rotation-only fast path, which this uses).

    down_body/axis_world below are algebraically reduced from the general
    rb.quat_rotate_vector[_inv]_s(q, (0,0,+-1)) — only phi (from
    down_body's x,y) and lean (from axis_world's z alone) are ever read, so
    the unused third/other components are never computed. Same formulas as
    the general rotate functions, just with the zero terms from rotating a
    pure-Z unit vector dropped algebraically, not approximated."""
    w, x, y, z = q
    down_x = 2.0 * (y * w - x * z)
    down_y = -2.0 * (y * z + x * w)
    dxy_norm = math.hypot(down_x, down_y)
    phi = math.atan2(down_y, down_x) if dxy_norm > 1e-9 else 0.0
    axis_world_z = 1.0 - 2.0 * (x * x + y * y)
    lean = math.acos(max(-1.0, min(1.0, axis_world_z)))
    a_tip = min(b.tip_r_flat, b.tip_r_curv * math.sin(lean + params.LEAN_0_RAD))
    h_tip = max(b.com_hr * b.r_max, 1e-6)
    return (a_tip * math.cos(phi), a_tip * math.sin(phi), -h_tip)


def _rotational_torque(q, omega_body, b, params, grip):
    """Gravity-pivot + Coulomb contact-friction + aerodynamic drag torque,
    body frame — replaces the old three-way split (K_DRAG-style quadratic
    drag + Coulomb tip torque alpha_tip + the K_WOBBLE amplitude/frequency
    wobble oscillator) with physically-grounded mechanisms. Run through
    Euler's equations by the caller, gravity torque alone produces genuine
    precession AND nutation with no separate oscillator; contact friction
    damps nutation (the "sleep" transition) the way real contact friction
    does. `grip` is the tilt-alignment factor already computed in step 0
    (contact_tilt_factor) — shared so a top fighting the slope loses
    traction here too, not just in the drive terms. Takes q/omega_body as
    explicit arguments (not read off `b`) so RK4's intermediate stages get
    correctly-updated torques, not just the value from the start of the
    substep.

    Contact friction's lever arm for SPIN-axis decay is just a_tip (a few
    mm — the tip's own contact-patch radius), not the much larger COM-to-
    tip height that dominates the gravity/precession torque: a horizontal
    friction force at a contact point offset mostly VERTICALLY from the COM
    produces torque mainly about the HORIZONTAL axes (precession/nutation),
    barely the spin axis. Measured directly: with tip friction as the only
    drain, a launched top's spin barely decayed over 300s. Real tops lose
    spin to aerodynamic drag as much as tip friction — reintroduce it as an
    actual torque (not the old scalar dspin/dt term) opposing the full
    angular velocity vector, reusing K_DRAG (Unit-1's analytically-derived
    drag constant) and the existing per-body k_drag_scale normalization.

    q/omega_body are scalar (w,x,y,z)/(x,y,z) tuples and the return is a
    scalar tuple, not numpy — see _contact_point_body's docstring for why
    (this function is what's actually called up to 4x per RK4 substep)."""
    G = _param(params, "G_MM_S2", 9806.65)
    LAMBDA = _param(params, "LAMBDA_REG_MM_S", 5.0)

    r_contact_body = _contact_point_body(q, b, params)

    # Shared rotation-matrix terms, computed ONCE for this q and reused
    # below for every rotate call in this function (4 of them: Fg_body,
    # omega_world, r_contact_world, F_friction_body) — rb.quat_rotate_
    # vector[_inv]_s would otherwise each independently recompute the same
    # 9 products from scratch. This function runs up to 4x per RK4
    # substep, tens of thousands of times per battle, so the redundant
    # recomputation is real, measured cost (see rigidbody.py's scalar-path
    # docstring for the same class of optimization). r00..r22 is R(q),
    # body->world (R @ v_body = v_world); its transpose (swap ij<->ji) is
    # world->body, used for the one inverse rotation below.
    w, x, y, z = q
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    r00, r01, r02 = 1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)
    r10, r11, r12 = 2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)
    r20, r21, r22 = 2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)

    def rot_fwd(v):
        return (r00 * v[0] + r01 * v[1] + r02 * v[2],
                r10 * v[0] + r11 * v[1] + r12 * v[2],
                r20 * v[0] + r21 * v[1] + r22 * v[2])

    def rot_inv(v):
        return (r00 * v[0] + r10 * v[1] + r20 * v[2],
                r01 * v[0] + r11 * v[1] + r21 * v[2],
                r02 * v[0] + r12 * v[1] + r22 * v[2])

    fg_c = -b.mass * G
    Fg_body = rot_inv((0.0, 0.0, fg_c))
    # Torque about COM: gravity itself contributes ZERO (it acts AT the
    # COM). What actually produces precession is the ground's NORMAL
    # REACTION force at the offset contact point, which — for a top not
    # accelerating vertically — is F_normal ~= -Fg (upward, opposing
    # gravity). tau = r_contact_body x F_normal = r_contact_body x (-Fg) =
    # -(r_contact_body x Fg_body) = Fg_body x r_contact_body (cross-product
    # antisymmetry, a x b = -(b x a) — swapping operand order is the
    # negation, at zero extra cost in this 4x-per-substep hot path): the
    # negation is physically required, not a style choice. Fixed
    # 2026-07-13 (found via playtest feedback that precession/orbital-
    # travel direction looked wrong): the un-negated form was silently
    # precessing OPPOSITE the real gyroscopic sense (verified against the
    # classical "a spinning top precesses the same rotational way it
    # spins" result, both analytically and numerically — see
    # docs/rigidbody-acceptance-criteria.md's changelog). Slipped past
    # score_rigidbody.py's crit2 because that check only ever compared
    # abs(precession rate) to theory, never direction — also fixed, see
    # that file.
    #
    # Airborne (Phase 2, 2026-07-13): this torque is DERIVED from the
    # ground's normal reaction force at the contact point — mid-flight
    # there is no ground, so no such force exists, and continuing to apply
    # it would precess the body around a phantom pivot. A body in free
    # flight shows genuine torque-free tumbling (angular momentum exactly
    # conserved), itself correct, interesting physics for an asymmetric
    # top, not a degenerate case. This is a REQUIRED physics correction,
    # not a judgment call — score_airtime.py crit4 gates it directly.
    tau_gravity = (0.0, 0.0, 0.0) if b.airborne else rb.cross3_s(Fg_body, r_contact_body)

    N = b.mass * G * grip
    omega_world = rot_fwd(omega_body)
    r_contact_world = rot_fwd(r_contact_body)
    v_slip_world = rb.cross3_s(omega_world, r_contact_world)
    slip_mag = rb.norm3_s(v_slip_world)
    denom = math.sqrt(slip_mag * slip_mag + LAMBDA * LAMBDA)
    F_friction_world = tuple(-b.mu_tip * N * c / denom for c in v_slip_world)
    F_friction_body = rot_inv(F_friction_world)
    tau_friction = rb.cross3_s(r_contact_body, F_friction_body)

    K_DRAG = _param(params, "K_DRAG_RESID", params.K_DRAG)
    omega_mag = rb.norm3_s(omega_body)
    coeff = -K_DRAG * b.k_drag_scale * b.I_spin * omega_mag
    tau_aero = tuple(coeff * w for w in omega_body)

    return tuple(g + f + a for g, f, a in zip(tau_gravity, tau_friction, tau_aero))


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

        # Vertical kick (Phase 2, 2026-07-13): a phenomenological term, not
        # a first-principles 3D contact derivation (r_env is a documented
        # Z-collapsed projection, so there's no real 3D contact point for
        # the linear impulse) — matches the existing gear-tooth lobe-strike
        # precedent above: reuses the SAME phi (contour-slope) signal, so a
        # smooth/near-circular contour (phi~0) produces ~0 kick even on a
        # hard hit, while a lobed/spiky top launches real airtime. Applied
        # to BOTH bodies (a strike launches both sides of the contact).
        K_VKICK = _param(params, "K_VKICK", 0.15)
        vz_kick = K_VKICK * abs(math.sin(phi)) * abs(J)
        if vz_kick > 0.0:
            b1.vz += vz_kick / b1.mass
            b1.airborne = True
            b2.vz += vz_kick / b2.mass
            b2.airborne = True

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

        # --- transverse (off-axis) angular impulse: rigid-body port
        # (Phase 1b, 2026-07-11). The SAME normal+tangential impulse above,
        # applied at a 3D lever arm from each body's own COM to the contact
        # point (horizontal: the existing r1/r2 contact radius, toward the
        # other body; vertical: +h_tip above COM, see
        # K_COLLISION_LEVER_FRAC in params.py), produces a genuine torque —
        # this is what lets a hit knock a top's spin axis off-kilter
        # (lean/nutation), not just change its planar velocity/Z-spin the
        # way the pre-port model did. Angular impulse dL = r x J_vec,
        # dOmega = I^-1 . dL in the body's own principal frame.
        #
        # Only the TRANSVERSE (X,Y body-frame) components are applied — the
        # Z-axis (spin) component of r x J_vec (algebraically, exactly
        # r*Jt: the tangential impulse's torque about the true contact
        # radius; the normal impulse J contributes nothing to it) is
        # deliberately dropped. This isn't a literal duplicate of the
        # existing gear-mesh spin-steal/lobe-drain mechanisms above (those
        # scale with J via an independently-tunable lever, K_STEAL_LEVER_MM
        # — a different quantity, not double-counted) — it's a choice not
        # to introduce a SECOND, uncoordinated Z-axis transfer pathway
        # alongside the existing authored one, which could stack or fight
        # it unpredictably. A friction-driven Z-axis torque scaling with
        # actual contact geometry is a real, currently-unmodeled effect,
        # left for a future pass if spin-steal ever needs re-deriving from
        # first principles instead of its own hand-tuned budget. This
        # addition is purely new: it touches a degree of freedom
        # (transverse omega) nothing else in this function reads or writes.
        K_LEVER = _param(params, "K_COLLISION_LEVER_FRAC", 1.0)
        Fx = J * snx + Jt * tx
        Fy = J * sny + Jt * ty
        h_tip1 = max(b1.com_hr * b1.r_max, 1e-6) * K_LEVER
        h_tip2 = max(b2.com_hr * b2.r_max, 1e-6) * K_LEVER
        for body, r_lever, J_vec in (
            (b1, (r1 * nx, r1 * ny, h_tip1), (-Fx, -Fy, 0.0)),
            (b2, (-r2 * nx, -r2 * ny, h_tip2), (Fx, Fy, 0.0)),
        ):
            dL_world = rb.cross3_s(r_lever, J_vec)
            dL_body = rb.quat_rotate_vector_inv_s(tuple(body.q), dL_world)
            I1, I2, _ = body.I_diag
            body.omega_body[0] += dL_body[0] / I1
            body.omega_body[1] += dL_body[1] / I2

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
    K_QUAKE_RATE = _param(params, "K_QUAKE_RATE", 0.03)
    K_QUAKE_HOP = _param(params, "K_QUAKE_HOP", 220.0)
    K_QUAKE_DRAIN = _param(params, "K_QUAKE_DRAIN", 2.5)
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

    ROT_CAP_RAD_SINGLE = math.radians(_param(params, "SPIN_ROT_MAX_DEG_SINGLE", 10.0))
    N_SUB_SPIN_MAX = int(_param(params, "N_SUB_SPIN_MAX", 2000))

    def frame_n_sub(live):
        """Substeps for this frame: the looser of two independent gates.
        Spin gate (rigidbody.py's Euler-equations stiffness, fires on spin
        magnitude ALONE — an isolated high-spin body gets refinement too,
        unlike before) OR contact gate (contour-sampling aliasing, only
        fires when some live pair could touch within the frame)."""
        spin_max = max((np.max(np.abs(b.omega_body)) for b in live), default=0.0)
        n_spin = int(math.ceil(DT * spin_max / ROT_CAP_RAD_SINGLE)) if spin_max > 0 else 1
        n_spin = max(n_sub_base, min(n_spin, N_SUB_SPIN_MAX))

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
            return n_spin
        spin_max_contact = max(abs(b.spin) for b in live)
        n_fine = int(math.ceil(DT * spin_max_contact / ROT_CAP_RAD)) if spin_max_contact > 0 else 1
        n_contact = max(n_sub_base, min(n_fine, N_SUB_CONTACT_MAX))
        return max(n_spin, n_contact)

    def a_tip_of(b):
        """Effective contact lever [mm]: a flat rides its rim at any lean; a
        curved tip's contact walks out as r_curv*sin(lean); a needle stays
        near-axis. LEAN_0 keeps a resting top on a small physical patch."""
        return min(b.tip_r_flat, b.tip_r_curv * math.sin(b.lean + LEAN_0))

    t = t_start
    n_steps = int(round((T_MAX - t_start) / DT))
    for istep in range(n_steps + 1):
        active = [b for b in bodies if b.t_birth <= t + 1e-9]

        # Quake bit: deterministic per-frame trigger, computed ONCE here
        # using this frame's start time t — NOT inside the substep loop
        # below, whose iteration count (frame_n_sub) varies with spin/
        # contact state. Evaluating per-substep would let the SAME event
        # fire multiple times in a high-substep-count frame, or be skipped
        # if the gate window fell between substeps of a different frame —
        # a bug the plan's own design pass caught and called out explicitly.
        # Applied BEFORE emission (not after) so the kicked state is what
        # actually gets recorded, and quake_event aligns exactly with the
        # step where it happened — an honest, auditable-from-the-trajectory
        # record, not a same-step-but-pre-kick snapshot.
        quake_fired = {}
        for b in active:
            if not b.alive or b.tip_type != "quake":
                continue
            if _quake_phase(b, t) <= 1.0 - K_QUAKE_RATE:
                continue
            spin_frac = abs(b.spin) / max(b.spin_0, 1e-9)
            vz_hop = K_QUAKE_HOP * spin_frac
            v_lateral = 0.4 * vz_hop
            dir_angle = _quake_direction(b, t)
            # Funded from spin, exactly like the drive channel's alpha_tip
            # drain and the lobe-strike/bite mechanisms: the injected KE
            # (vertical + lateral) must be paid for, not manufactured.
            # Capped per-event (QUAKE_DRAIN_CAP_FRAC) so a body deep into
            # its life (small |spin|, small spin_frac, but nonzero) can't
            # have a pathological event drain more than a small fraction
            # of what spin it has left.
            ke_injected = 0.5 * b.mass * (vz_hop * vz_hop + v_lateral * v_lateral)
            dspin = K_QUAKE_DRAIN * ke_injected / (b.I_spin * max(abs(b.spin), 1e-9))
            dspin = min(dspin, QUAKE_DRAIN_CAP_FRAC * abs(b.spin))
            b.spin -= math.copysign(dspin, b.spin)
            b.vz += vz_hop
            b.vx_imp += v_lateral * math.cos(dir_angle)
            b.vy_imp += v_lateral * math.sin(dir_angle)
            b.airborne = True
            quake_fired[b.id] = True

        # emit (lean/lean_az/spin are already synced from the last substep's
        # rigid-body integration — no separate recompute needed)
        for b in active:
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
                # Transverse angular-velocity components (body frame) — additive
                # ahead of Phase 2's full quaternion schema cutover, so energy
                # checks can compute true rotational KE (0.5*sum(I_i*w_i^2)) now
                # instead of the scalar-spin-only approximation that misses
                # nutation KE entirely.
                "wx": round(float(b.omega_body[0]), 5),
                "wy": round(float(b.omega_body[1]), 5),
                # Vertical (airtime) state — additive (Phase 2, 2026-07-13),
                # schema stays "2". z is LOCAL-RELATIVE height above the
                # dish surface at (x,y): world render height is
                # dish_height(r)+z. Older trajectories lack these fields;
                # consumers fall back to z=0/vz=0/airborne=False.
                "z": round(b.z, 4),
                "vz": round(b.vz, 4),
                "airborne": b.airborne,
                # Quake bit event marker (Phase 3, 2026-07-13) — True on
                # exactly the step where a quake trigger fired this frame
                # (applied before emission, so this step's vz/spin already
                # reflect the kick). Older trajectories/non-quake tips
                # default False.
                "quake_event": quake_fired.get(b.id, False),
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
                # 0a. vertical (airtime) integration — MUST run before grip
                #    (step 0) and the rotational torque call (steps 1-2):
                #    both need THIS substep's current airborne state (grip
                #    forced to 0 below; gravity-pivot torque suspended
                #    inside _rotational_torque). Simple ballistic (semi-
                #    implicit Euler), not RK4 — vertical motion has none of
                #    the gyroscopic stiffness that justifies RK4 for
                #    orientation, and every existing translational channel
                #    is already plain symplectic Euler, not RK4. Landing is
                #    a heavily damped bounce (K_LAND_REST), snapped to rest
                #    below a small residual-velocity floor (V_LAND_STOP_MM_S)
                #    so it doesn't micro-bounce forever; a real (if small)
                #    bounce keeps airborne=True for one more flight.
                if b.airborne:
                    b.vz -= G * dt_sub
                    b.z += b.vz * dt_sub
                    if b.z <= 0.0:
                        b.z = 0.0
                        K_LAND_REST = _param(params, "K_LAND_REST", 0.15)
                        V_LAND_STOP = _param(params, "V_LAND_STOP_MM_S", 5.0)
                        v_land = -b.vz * K_LAND_REST
                        if abs(v_land) > V_LAND_STOP:
                            b.vz = v_land
                            b.airborne = True
                        else:
                            b.vz = 0.0
                            b.airborne = False

                # 0. contact grip: r0 is the pre-move position this substep,
                #    shared by the tilt-dependent normal force below (tip
                #    torque, drive accel, and the new bite term all use the
                #    SAME grip factor so a top that's fighting the slope
                #    loses traction everywhere at once, not just partially).
                #    Forced to 0 while airborne (Phase 2) — nothing to grip
                #    mid-flight — which automatically zeroes tip-drive
                #    (a_cmd/a_bite, both scale with grip) and the rotational
                #    Coulomb friction torque (N = mass*G*grip) with no
                #    separate gate needed at either site.
                r0 = math.hypot(b.x, b.y)
                grip = 0.0 if b.airborne else contact_tilt_factor(b, r0, params)

                # 1+2. rigid-body rotational update: gravity-pivot + Coulomb
                #    contact-friction torque (see _rotational_torque), RK4-
                #    integrated through Euler's equations — replaces the old
                #    split of quadratic/Coulomb spin decay (step 1) and the
                #    wobble-oscillator lean update (step 2) with one
                #    physically-grounded mechanism. az_out is the outward
                #    radial azimuth at b's position (used by the drive terms
                #    below; independent of the orientation update). Uses
                #    rigidbody.py's scalar rotation-only fast path (not the
                #    generic numpy state-vector API) — this call runs up to
                #    4x per substep, tens of thousands of times per battle,
                #    and battle.py never uses rk4_step's translational DOF
                #    (position/velocity are tracked separately below via
                #    vx_imp/vx_drv/vx_grv) — see rigidbody.py's scalar-path
                #    docstring for the ~10x measured speedup this buys back.
                def _torque_fn(q_t, w_t, _b=b, _params=params, _grip=grip):
                    return _rotational_torque(q_t, w_t, _b, _params, _grip)
                # Pull in any legacy scalar-spin mutation (wall scrub /
                # spin-steal, both still applied to b.spin directly — see
                # steps 4 and 6 below) made since the last sync. Without
                # this, those writes are silently discarded: b.spin is a
                # DERIVED mirror of b.omega_body[2] (_sync_derived_pose
                # below), so the next integration would otherwise re-derive
                # b.spin from the stale, pre-mutation omega_body.
                b.omega_body[2] = b.spin
                new_q, new_w = rb.rk4_step_rotation(
                    tuple(b.q), tuple(b.omega_body), dt_sub, b.I_diag, _torque_fn)
                b.q = np.array(new_q)
                b.omega_body = np.array(new_w)
                _sync_derived_pose(b)
                az_out = math.atan2(b.y, b.x) if r0 > 1e-9 else 0.0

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
                # TIP_SAT_EXP only applies to tip types with an explicit
                # TIP_SAT_MM_BY_TYPE entry (point/ball) — gated 2026-07-13
                # after discovering the exponent applied globally is NOT
                # "barely affected" for flat/rubber as first assumed (a
                # sat_base=0.5 -> 0.5**1.6=0.33 real reduction), which shifted
                # wall-arrival dynamics enough to break score_wall.py crit6
                # and score_stadium.py crit3. Scoping the exponent to only
                # the tips it's meant to differentiate keeps every other tip
                # type's physics byte-identical to pre-Phase-1.
                if b.tip_type in TIP_SAT_MM_BY_TYPE:
                    sat_mm = TIP_SAT_MM_BY_TYPE[b.tip_type]
                    sat_exp = _param(params, "TIP_SAT_EXP", 1.6)
                else:
                    sat_mm = _param(params, "TIP_SAT_MM", 2.0)
                    sat_exp = 1.0
                sat_base = a_tip / (a_tip + sat_mm)
                sat = sat_base ** sat_exp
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
                #     damps the channel so radial surges settle. Suspended
                #     entirely while airborne (Phase 2) — this whole channel
                #     models a surface-constraint reaction (both the pull
                #     and its rolling-resistance decay), and there's no
                #     surface constraint mid-air; vx_grv/vy_grv simply hold
                #     their pre-liftoff value until landing.
                if not b.airborne:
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

                # 3. impulse velocity decays (floor friction) — gated off
                #    while airborne (Phase 2): floor friction with no floor.
                if not b.airborne:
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
                        wall_angle = math.atan2(e_ry, e_rx)
                        r_blade = b.r_at(wall_angle)
                        dspin = (_param(params, "WALL_SPIN_SCRUB", 0.2)
                                 * J_wall * r_blade / b.I_spin)
                        dspin = min(dspin,
                                    _param(params, "WALL_SCRUB_CAP", 0.05) * abs(b.spin))
                        b.spin -= math.copysign(dspin, b.spin)

                        # Vertical kick (Phase 2, 2026-07-13): same
                        # phenomenological form as _resolve_contact's,
                        # reusing this body's own contour slope at the wall
                        # contact angle (phi_wall) so a smooth rim slides
                        # along the wall with ~0 airtime while a lobed/spiky
                        # rim genuinely bounces off it.
                        wall_slope = b.slope_at(wall_angle)
                        phi_wall = math.atan2(wall_slope, max(r_blade, 1e-6))
                        K_VKICK_WALL = _param(params, "K_VKICK_WALL", 0.15)
                        vz_kick_wall = K_VKICK_WALL * abs(math.sin(phi_wall)) * abs(J_wall) / b.mass
                        if vz_kick_wall > 0.0:
                            b.vz += vz_kick_wall
                            b.airborne = True

                        # --- transverse (off-axis) angular impulse: rigid-
                        # body port (Phase 1c, 2026-07-12). Same pattern as
                        # _resolve_contact's collision torque — the wall
                        # recoil impulse (magnitude J_wall, direction -e_r:
                        # the wall pushes the body back toward center)
                        # applied at a 3D lever arm from COM to the wall-
                        # contact point (horizontal: r_blade toward the
                        # wall, the same bearing the spin-scrub above reads
                        # off b.r_at; vertical: +h_tip above COM, reusing
                        # K_COLLISION_LEVER_FRAC — the same physical "how
                        # far above COM does a side impact land" convention,
                        # whether the impact is another top or the wall).
                        # Only transverse (X,Y body-frame) components are
                        # applied — same rationale as _resolve_contact's:
                        # the Z-axis stays with the existing budgeted
                        # spin-scrub above, not this new mechanism.
                        K_LEVER = _param(params, "K_COLLISION_LEVER_FRAC", 1.0)
                        h_tip_wall = max(b.com_hr * b.r_max, 1e-6) * K_LEVER
                        r_lever = (r_blade * e_rx, r_blade * e_ry, h_tip_wall)
                        J_vec = (-J_wall * e_rx, -J_wall * e_ry, 0.0)
                        dL_world = rb.cross3_s(r_lever, J_vec)
                        dL_body = rb.quat_rotate_vector_inv_s(tuple(b.q), dL_world)
                        I1, I2, _ = b.I_diag
                        b.omega_body[0] += dL_body[0] / I1
                        b.omega_body[1] += dL_body[1] / I2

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

            # 7. topple check: b.lean is now the real orientation angle
            #    (body spin axis vs world vertical) instead of a heuristic
            #    wobble amplitude — same threshold constants, real physics.
            for b in live:
                if not b.alive:
                    continue  # already ring-out'd this substep
                if b.lean > LEAN_TOPPLE or abs(b.spin) < SPIN_TOPPLE:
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
                "I_diag": list(b.I_diag),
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
                # Quake energy-drain gain (Phase 3, 2026-07-13) — mirrors
                # alpha_tip_coeff's role: scorers rebuild the expected spin
                # payment for a quake_event step as
                #   k_quake_drain * ke_injected / (I_spin * |spin_before|)
                # from ke_injected = 0.5*mass*(vz_hop^2 + v_lateral^2),
                # itself reconstructable from the emitted vz jump alone.
                # Emitted for every body (0.0 for non-quake tips, which
                # never trigger an event so the coefficient is inert).
                "k_quake_drain": K_QUAKE_DRAIN if b.tip_type == "quake" else 0.0,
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
