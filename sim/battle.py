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

# Phase B severing hook: multiplies the tip-contact friction force's
# translation coupling ONLY (the torque side is untouched). Exists so gate
# self-tests can prove their criteria actually detect a missing
# force->COM coupling (the pre-Phase-B behavior) by monkey-patching it to
# 0.0 — same precedent as QUAKE_DRAIN_CAP_FRAC below. Any value != 1.0
# breaks energy honesty (a contact torque with no reaction force), so this
# must NEVER be tuned or shipped off-default.
K_TIP_COUPLE = 1.0

# Rail severing hook (Phase P, 2026-08-06): multiplies the return-rail
# mesh's SPIN reaction only (the tangential force side is untouched).
# Exists so score_pocket.py's self-test can prove its energy criterion
# detects an unpaid dash (translational KE appearing without the spin
# drain that funds it) — same precedent as K_TIP_COUPLE above. Any value
# != 1.0 breaks the mesh's dissipative-by-construction property, so this
# must NEVER be tuned or shipped off-default.
RAIL_SPIN_COUPLE = 1.0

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
        # NOTE: explicit None-checks, not `or` — a legitimate 0.0 (an ideal
        # point/ball tip has tip_r_flat_mm = 0.0, and mu_tip = 0.0 is a
        # meaningful frictionless test case) must not silently fall through
        # to the default. Caught by score_tipcontact's parity criterion when
        # `or` swallowed a 0.0 facet radius (real analyze.py props are
        # clamped >= 0.2 so live behavior never differed).
        _rf = props.get("tip_r_flat_mm")
        self.tip_r_flat = float(_rf if _rf is not None
                                else _param(params, "TIP_R_FLAT_DEFAULT_MM", 1.5))
        _rc = props.get("tip_r_curv_mm")
        self.tip_r_curv = float(_rc if _rc is not None
                                else _param(params, "TIP_R_CURV_DEFAULT_MM", 25.0))
        _mu = props.get("mu_tip")
        # MU_TIP_SCALE (Phase B): global floor-friction multiplier — mu is a
        # tip-material x floor-material pair; the per-bit props value is the
        # tip side, this dial is the stadium surface (community tunable).
        self.mu_tip = (float(_mu if _mu is not None
                             else _param(params, "MU_TIP_DEFAULT", 0.135))
                       * _param(params, "MU_TIP_SCALE", 1.0))
        # Facet half-angle of the exact facet+cap tip surface (Phase B):
        # the lean angle where contact transitions from the facet rim to
        # the spherical zone (tipcontact.facet_half_angle's scalar twin).
        # Clamped ratio handles r_flat >= r_curv (a sharp-edged flat tip:
        # alpha_f = pi/2, facet-rim contact at every playable lean).
        self.tip_alpha_f = math.asin(min(max(
            self.tip_r_flat / max(self.tip_r_curv, 1e-9), 0.0), 1.0))
        # Bit-tip TYPE (point/flat/ball/rubber/quake/unknown) — measured by
        # analyze.py from the bit mesh filename/geometry. Since Phase B the
        # physics reads only the measured geometry (tip_r_flat/tip_r_curv)
        # and mu_tip; tip_type itself feeds only the quake-bit trigger.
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
        #
        # LAUNCH ATTITUDE (Phase 1, 2026-08-05): `lean_deg` / `lean_az_deg`
        # seed a genuinely tilted launch. Until this existed every top left
        # the launcher perfectly upright — the single most behaviour-defining
        # launch DOF was simply absent, even though a real rip almost never
        # lands a top on its axis and the owner's playtest note is that "any
        # small launch tilt makes it drive hard like a wheel". lean_deg is the
        # angle between the spin axis and the WORLD vertical (not the local
        # surface normal — the launcher is held in the room, not normal to the
        # dish); lean_az_deg is the world-frame compass direction the axis
        # tips TOWARD, measured like every other azimuth here (0 = +x, 90 =
        # +y). Omitted / 0.0 leaves q exactly at identity, so every existing
        # launch, launch log and gate fixture is bit-identical.
        lean_0 = math.radians(float(launch.get("lean_deg", 0.0) or 0.0))
        if lean_0 == 0.0:
            self.q = np.array([1.0, 0.0, 0.0, 0.0])
        else:
            az_0 = math.radians(float(launch.get("lean_az_deg", 0.0) or 0.0))
            # tip +Z toward azimuth az_0: rotate about the horizontal axis
            # perpendicular to that direction (right-hand rule), which is
            # (-sin az, cos az, 0).
            s, c = math.sin(0.5 * lean_0), math.cos(0.5 * lean_0)
            self.q = np.array([c, -math.sin(az_0) * s, math.cos(az_0) * s, 0.0])
        # omega stays pure spin about the body's OWN axis: a launcher spins
        # the top about its shaft, whatever direction the shaft is pointing.
        self.omega_body = np.array([0.0, 0.0, self.spin])
        self.lean = 0.0
        self.lean_az = 0.0
        if lean_0 != 0.0:
            _sync_derived_pose(self)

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


def _outer_zones(params, R_BOWL):
    """The two OUTER stadium zone boundaries, ordered and self-consistent:
    (R_WALL, R_OUT). R_WALL is floored at R_BOWL (a config that sets it lower
    has no apron, not a negative one) and R_OUT at R_WALL.

    Deliberately not folded into a single _zone_radii(params) helper: the
    three dish_* functions are among the hottest in the engine and are called
    with r inside the centre dish the overwhelming majority of the time, so
    they resolve R_BOWL themselves and only reach for these two once a radius
    is genuinely past the dish."""
    R_WALL = max(_param(params, "R_WALL_MM", R_BOWL), R_BOWL)
    return R_WALL, max(_param(params, "R_OUT_MM", 110.0), R_WALL)


def dish_slope(r, params):
    """dz/dr of the stadium surface at radius r. THREE zones, one surface:

      centre dish   r <= R_BOWL    z' = TAN * (r/R_BOWL)^EXP
      outer apron   r <= R_WALL    z' = WALL_LEDGE_SLOPE (constant)
      boundary wall r >  R_WALL    z' ramps LEDGE -> WALL_RIM_SLOPE over the
                                   band, as u^WALL_PROFILE_EXP with
                                   u = (r - R_WALL)/(R_OUT - R_WALL)

    Flat middle -> slow tops wander the pocket; steep bowl wall -> fast tops
    ride it over a wide speed range; the gentle apron is where a genuinely
    over-speed top runs out to; and the boundary wall is the surface that
    turns it around.

    The wall BAND (2026-08-05, Phase 2) is what makes the boundary a piece of
    geometry rather than a spring constant. Before it, everything past R_BOWL
    was a constant-slope strip and containment came from K_WALL*depth plus a
    WALL_CLIMB_MM_S threshold — a phenomenological force with no surface
    behind it. Now the wall is just steep ground, containment comes from the
    same gravity + normal-force + friction path as the floor, and ring-out is
    emergent overshoot (the body genuinely climbs past R_OUT) rather than a
    threshold test. WALL_RIM_SLOPE defaults to WALL_LEDGE_SLOPE, which
    collapses the band to the constant-slope strip EXACTLY — a strict no-op
    for every pre-existing config.

    Box stadium: the floor is flat everywhere, so this returns 0 unconditionally
    — which alone zeroes the in-plane gravity pull (step 2c) and the slope-tilt
    component of lean/grip downstream, with no other code path needed."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    if r <= R_BOWL:
        return (_param(params, "BOWL_WALL_SLOPE", 0.9)
                * (r / R_BOWL) ** _param(params, "BOWL_PROFILE_EXP", 3.0))
    ledge = _param(params, "WALL_LEDGE_SLOPE", 0.15)
    rim = _param(params, "WALL_RIM_SLOPE", ledge)
    if rim == ledge:
        return ledge
    R_WALL, R_OUT = _outer_zones(params, R_BOWL)
    if r <= R_WALL:
        return ledge
    q = max(_param(params, "WALL_PROFILE_EXP", 2.0), 1e-9)
    u = (r - R_WALL) / max(R_OUT - R_WALL, 1e-9)
    return ledge + (rim - ledge) * u ** q


def dish_height(r, params):
    """z(r) of the stadium surface (integral of dish_slope; PE reference),
    matching dish_slope zone for zone.
    Box stadium: flat floor, height 0 everywhere (see dish_slope)."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    tan_w = _param(params, "BOWL_WALL_SLOPE", 0.9)
    p = _param(params, "BOWL_PROFILE_EXP", 3.0)
    z_rim = tan_w * R_BOWL / (p + 1.0)
    if r <= R_BOWL:
        return z_rim * (r / R_BOWL) ** (p + 1.0)
    ledge = _param(params, "WALL_LEDGE_SLOPE", 0.15)
    # Deliberately ONE expression for apron+wall (rather than accumulating
    # per zone): the constant-slope continuation z_rim + (r-R_BOWL)*ledge is
    # exactly the pre-Phase-2 formula, association and all, so a collapsed
    # band (rim == ledge) is bit-identical rather than merely equal to
    # within a few ULP. Criterion 6 of score_stadium_geometry.py gates that.
    z = z_rim + (r - R_BOWL) * ledge
    rim = _param(params, "WALL_RIM_SLOPE", ledge)
    if rim == ledge:
        return z
    R_WALL, R_OUT = _outer_zones(params, R_BOWL)
    if r <= R_WALL:
        return z
    q = max(_param(params, "WALL_PROFILE_EXP", 2.0), 1e-9)
    W = max(R_OUT - R_WALL, 1e-9)
    u = (r - R_WALL) / W
    return z + (rim - ledge) * W * u ** (q + 1.0) / (q + 1.0)


def surface_normal(x, y, params):
    """Upward UNIT normal of the stadium surface at (x, y), world frame.

    The stadium is a surface of revolution z = dish_height(r), so its upward
    normal is (-z'(r) * e_r, 1) / sqrt(1 + z'^2). A flat floor (the box
    stadium, the bowl's exact centre, or a zero-slope tuning config) returns
    EXACTLY (0, 0, 1), which every slope-relative code path below uses as a
    fast, bit-identical no-op branch — so flat-ground behaviour (and
    score_tipcontact's parity criterion against the flat-ground reference
    model) is untouched by the slope-relative frame.

    Added 2026-08-05 (spin-decay remediation, step 2). Before this, tip
    contact was solved entirely against the WORLD vertical — the long-
    documented "flat-Earth contact approximation" in
    docs/tipcontact-acceptance-criteria.md. That made an upright top sitting
    on a real slope read as contacting flat-on at the centre of its facet
    (full patch, no lever, no drive), when the physical truth is the exact
    opposite: a gyroscopically upright top on a tilted surface contacts the
    EDGE of its tip circle, and that edge drives it around the stadium like
    a wheel. See docs/handoffs/2026-08-05-phase-a-landed-and-next-steps.md
    §3 for the owner's playtest testimony this implements."""
    r = math.hypot(x, y)
    if r <= 1e-9:
        return (0.0, 0.0, 1.0)
    zp = dish_slope(r, params)
    if zp == 0.0:
        return (0.0, 0.0, 1.0)
    inv = 1.0 / math.sqrt(1.0 + zp * zp)
    k = -zp * inv / r
    return (k * x, k * y, inv)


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
    # The wall zone starts at R_WALL_MM, NOT at the end of the centre dish
    # (2026-08-05): the stadium is three zones — centre bowl (r <= R_BOWL),
    # a gentle outer APRON a fast top runs out onto, and only then the
    # boundary wall. Before the apron existed the two radii coincided, so
    # R_WALL_MM defaults to R_BOWL_MM and this is a strict no-op for any
    # config that doesn't set it.
    R_WALL = _param(params, "R_WALL_MM", params.R_BOWL_MM)
    R_OUT = _param(params, "R_OUT_MM", 110.0)
    if r <= 1e-9:
        return False, 0.0, 0.0, r - R_WALL, False
    e_x, e_y = b.x / r, b.y / r
    return (R_WALL < r <= R_OUT), e_x, e_y, (r - R_WALL), (r > R_OUT)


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


def dish_curvature(r, params):
    """d2z/dr2 of the stadium surface at radius r — the second derivative of
    dish_height, matching dish_slope term for term.

    The constraint-derived normal force (surface_load_factor) and the exact
    constrained radial dynamics (surface_radial_accel) both consume this.
    Inside the centre dish z'(r) = TAN*(r/R)^EXP, so z'' =
    TAN*EXP*r^(EXP-1)/R^EXP; the outer apron has constant slope, so z'' = 0
    there (the kink at R_BOWL is the same one dish_slope already has — a real
    crease in the modelled surface, not an artefact of differentiating it);
    the boundary wall band ramps and so has real curvature of its own — which
    is exactly the term that makes a steep wall turn a fast top around
    (see surface_radial_accel). Box stadium: flat floor, 0 everywhere, same as
    dish_slope."""
    if _param(params, "STADIUM_SHAPE", "bowl") == "box":
        return 0.0
    R_BOWL = params.R_BOWL_MM
    if r > R_BOWL:
        ledge = _param(params, "WALL_LEDGE_SLOPE", 0.15)
        rim = _param(params, "WALL_RIM_SLOPE", ledge)
        if rim == ledge:
            return 0.0
        R_WALL, R_OUT = _outer_zones(params, R_BOWL)
        if r <= R_WALL:
            return 0.0
        q = max(_param(params, "WALL_PROFILE_EXP", 2.0), 1e-9)
        W = max(R_OUT - R_WALL, 1e-9)
        # Same apex-singularity convention as the centre dish below: q < 1
        # makes u^(q-1) genuinely singular at the band's inner edge, which is
        # a property of that surface. Floor u rather than invent a value.
        u = max((r - R_WALL) / W, 1e-9)
        return (rim - ledge) * q * u ** (q - 1.0) / W
    p = _param(params, "BOWL_PROFILE_EXP", 3.0)
    tan_w = _param(params, "BOWL_WALL_SLOPE", 0.9)
    if p == 0.0:
        return 0.0          # cone: constant slope, no curvature anywhere
    # EXP < 1 makes the profile genuinely singular at the apex (r^(p-1) -> inf),
    # which is a property of that surface, not of this code. The origin is
    # unreachable through surface_load_factor (it short-circuits at r <= 1e-9),
    # so floor r rather than inventing a finite value the surface doesn't have.
    return tan_w * p * (max(r, 1e-9) / R_BOWL) ** (p - 1.0) / R_BOWL


def surface_load_factor(b, params, vcx, vcy):
    """Normal-force LOAD FACTOR: N / (m*g*cos(slope)), dimensionless, >= 0.

    Phase 1 (2026-08-05). The normal force was quasi-static — `m*g*cos(slope)`
    — which is the force needed to hold a body at REST on the slope. A
    grounded body is not at rest: its COM is slaved to the stadium surface
    (z_com = dish_height(r) + h, while grounded), so it has a real vertical
    acceleration whenever it moves across curved ground, and the surface must
    supply it. A top banked into a fast orbit presses HARDER into the dish;
    that load transfer is missing from a quasi-static N.

    Derivation. Newton on the COM: m*a = N*n_hat + F_friction + F_gravity.
    Friction lies in the tangent plane, so projecting onto n_hat kills it:

        N = m * (a . n_hat + g * n_z)

    The constraint gives the vertical part: z_com" = z"(r)*rdot^2 + z'(r)*rddot,
    and in polar coordinates rddot = a_r + v_phi^2/r. Substituting, with
    n_hat = (-z' e_r + e_z)/sqrt(1+z'^2), the in-plane acceleration a_r
    CANCELS EXACTLY:

        a . n_hat = (-z'*a_r + z"*rdot^2 + z'*a_r + z'*v_phi^2/r)/sqrt(1+z'^2)
                  = (z"*rdot^2 + z'*v_phi^2/r) / sqrt(1+z'^2)

    so N depends only on position and VELOCITY, never on the in-plane forces.
    That is what makes this well-posed rather than circular: N feeds the
    friction force, and if N depended on the friction force we would need an
    implicit solve every substep. It does not. Dividing through by
    m*g*n_z = m*g/sqrt(1+z'^2):

        load = 1 + (z"*rdot^2 + z'*v_phi^2/r) / g

    Flat ground (box stadium, the bowl's exact centre, a zero-slope config)
    gives exactly 1.0, so this is a strict no-op there.

    Clamped at 0: a negative N means the surface would have to PULL the body
    down to keep it on the constraint, i.e. the body has left the ground. The
    vertical-DOF substrate (Phase 2, 2026-07-13) already owns airtime via
    explicit kicks; unloading into a genuine ballistic launch off a convex
    crest is real physics this does not yet model, and the clamp is the
    conservative floor until it does."""
    G = _param(params, "G_MM_S2", 9806.65)
    r = math.hypot(b.x, b.y)
    if r <= 1e-9:
        return 1.0
    zp = dish_slope(r, params)
    zpp = dish_curvature(r, params)
    if zp == 0.0 and zpp == 0.0:
        return 1.0
    ex, ey = b.x / r, b.y / r
    rdot = vcx * ex + vcy * ey
    v_phi = -vcx * ey + vcy * ex
    a_n = zpp * rdot * rdot + zp * v_phi * v_phi / r
    return max(0.0, 1.0 + a_n / G)


def surface_radial_accel(r, rdot, v_phi, params):
    """In-plane radial acceleration of a body CONSTRAINED to the stadium
    surface z = h(r), in mm/s^2 (negative = inward). This is the whole of
    step 2c's stadium channel.

    Phase 2 (2026-08-05). The engine integrates position in the flat
    horizontal plane, so everything the surface does to in-plane motion has
    to arrive as an in-plane acceleration. The previous model supplied only
    gravity's along-slope component, projected horizontally:

        a_r = -g*h'/(1 + h'^2)              (SURFACE_CONSTRAINT = 0)

    That is the right FORCE, but a constraint is not only a force. Working
    the Lagrangian for a particle on a surface of revolution (coords r, phi;
    T = m/2*[(1+h'^2)*rdot^2 + r^2*phidot^2], V = m*g*h):

        (1+h'^2)*rddot + h'*h''*rdot^2 - r*phidot^2 + g*h' = 0
      => rddot = [v_phi^2/r - g*h' - h'*h''*rdot^2] / (1 + h'^2)

    Two terms were missing, and both are constraint effects rather than
    forces. Subtracting the free-plane centripetal term v_phi^2/r that
    Cartesian integration already supplies:

        a_r = -[h'*(g + h''*rdot^2) + h'^2*v_phi^2/r] / (1 + h'^2)

    Both vanish identically at h' = 0, so flat ground (the box stadium, the
    bowl's exact centre) is untouched, and on the shallow centre dish
    (h' <= 0.5) they are a ~20% correction. On a steep wall they decide
    everything:

      * the (1+h'^2) EFFECTIVE MASS on radial motion. A body climbing a steep
        wall is mostly moving VERTICALLY; its horizontal coordinate barely
        advances. Dropping this factor let the centripetal term push outward
        at full strength against a gravity term that had been divided by it.
      * the WALL-CURVATURE choke, -h'*h''*rdot^2. Radial speed carried into
        a surface that is bending upward is spent turning.

    Consequence, and the reason this is the Phase 2 rooting: a steady
    circular orbit needs rdot = rddot = 0, i.e.

        v_phi^2 / r = g * h'  =  g * tan(beta)

    which is the textbook BANKED TURN. The previous model's balance was
    v^2/r = g*sin(beta)*cos(beta), whose maximum over all slopes is g/2 —
    the origin of the long-standing "sin*cos <= 0.5 caps containment for ANY
    slope, so holding 3.6 m/s needs a 1.9 m stadium" conclusion in
    docs/handoffs/2026-08-05-slope-contact-frame-measurements.md §3 and
    docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md §4. That
    cap is an ARTEFACT of the dropped constraint factor, not physics:
    g*tan(beta) is unbounded, so a near-vertical wall contains any speed (a
    wall of death). Containment is a geometry problem after all.

    Cross-check against Phase 1, which is independent code derived
    independently: on the banked orbit above, surface_load_factor gives
    load = 1 + h'*(g*h')/g = 1 + h'^2, so N = m*g*n_z*load =
    m*g*sqrt(1+h'^2) = m*g/cos(beta) — the textbook banked-turn normal
    force. Two formulas, one classical result. Gated as criterion 3.

    Staged default-off (SURFACE_CONSTRAINT = 0) like SLOPE_CONTACT_FRAME /
    LOAD_TRANSFER / C_ROLL / D_RIM_MM: at the default this returns the
    previous expression verbatim."""
    G = _param(params, "G_MM_S2", 9806.65)
    zp = dish_slope(r, params)
    if zp == 0.0:
        return 0.0
    if not _param(params, "SURFACE_CONSTRAINT", 0):
        return -G * zp / (1.0 + zp * zp)
    zpp = dish_curvature(r, params)
    return -(zp * (G + zpp * rdot * rdot)
             + zp * zp * v_phi * v_phi / max(r, 1e-9)) / (1.0 + zp * zp)


def normal_force(b, params, vcx=0.0, vcy=0.0):
    """Contact normal force [g*mm/s^2] from the surface constraint:
    m*g*cos(slope) * surface_load_factor(...). See that function."""
    G = _param(params, "G_MM_S2", 9806.65)
    r = math.hypot(b.x, b.y)
    zp = dish_slope(r, params)
    n_z = 1.0 / math.sqrt(1.0 + zp * zp)
    return b.mass * G * n_z * surface_load_factor(b, params, vcx, vcy)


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


def _contact_point_body(q, b, params, down_body=None):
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
    rb.quat_rotate_vector[_inv]_s(q, (0,0,+-1)) — same formulas as the
    general rotate functions, just with the zero terms from rotating a
    pure-Z unit vector dropped algebraically, not approximated.

    Phase B (2026-07-19): direct scalar port of tipcontact.py's EXACT
    facet+cap lowest-point solve (gated by score_tipcontact.py, incl. a
    parity criterion against this port). The tip surface is a flat facet of
    radius tip_r_flat truncating a sphere of radius tip_r_curv; below the
    facet half-angle alpha_f the contact is the downhill FACET-RIM point
    (offset r_flat), above it the spherical-zone point (offset
    r_curv*sin(lean)) — i.e. offset max(r_flat, r_curv*sin(lean)), where
    the old heuristic used min(tip_r_flat, tip_r_curv*sin(lean+LEAN_0_RAD))
    — a DIFFERENT surface (a cap pinned at an outer rim), which
    underweighted leaned flat tips and needed the LEAN_0_RAD floor to give
    a resting top any lever at all. The exact solve needs no floor: the
    facet rim provides the near-upright lever, and the drilling term in
    _contact_torque_force handles exactly-upright spin.

    Step 2 (2026-08-05): `down_body` generalizes "down" from the world
    vertical to the LOCAL SURFACE normal — the unit vector pointing INTO the
    stadium surface, expressed in the body frame. The lean angle this solve
    branches on is then the body axis's tilt away from the local surface
    normal, which is the angle that actually decides whether the tip sits
    flush or rides its rim. Passing None keeps the world-vertical solve
    (algebraically reduced from rotating (0,0,-1) into the body frame), which
    is what flat ground and every external caller get — bit-identical to the
    pre-step-2 code, so score_tipcontact's flat-ground parity criterion is
    untouched. See surface_normal()."""
    if down_body is None:
        w, x, y, z = q
        down_x = 2.0 * (y * w - x * z)
        down_y = -2.0 * (y * z + x * w)
        down_z = -(1.0 - 2.0 * (x * x + y * y))
    else:
        down_x, down_y, down_z = down_body
    dxy_norm = math.hypot(down_x, down_y)
    # lean measured from the supplied "up" (-down_body): acos(axis . up)
    lean = math.acos(max(-1.0, min(1.0, -down_z)))
    h_tip = max(b.com_hr * b.r_max, 1e-6)
    if lean < b.tip_alpha_f:
        # facet regime: downhill point of the facet rim
        if dxy_norm < 1e-9:
            return (0.0, 0.0, -h_tip)
        a = b.tip_r_flat
        return (a * down_x / dxy_norm, a * down_y / dxy_norm, -h_tip)
    # cap regime: sphere-center + r_curv * down_body
    cz = b.tip_r_curv * math.cos(b.tip_alpha_f) - h_tip
    rc = b.tip_r_curv
    return (rc * down_x, rc * down_y, cz + rc * down_z)


def _tip_consts(params):
    """Resolve _contact_torque_force's run-constant params ONCE.

    _contact_torque_force runs up to 4x per RK4 substep (~1.2M calls in a
    20 s two-body battle) and every _param call is a getattr on a value that
    cannot change within a run. simulate_battle resolves this tuple once and
    threads it into the hot path; external callers (score gates, via
    _rotational_torque) omit it and pay the lookups exactly as before.
    Pure perf — the resolved values are identical either way.
    """
    return (_param(params, "G_MM_S2", 9806.65),
            _param(params, "LAMBDA_REG_MM_S", 5.0),
            _param(params, "A_PATCH_MAX_MM", 1.0),
            _param(params, "K_DRAG_RESID", params.K_DRAG),
            _param(params, "C_ROLL", 0.0),
            _param(params, "D_RIM_MM", 0.0),
            bool(_param(params, "SLOPE_CONTACT_FRAME", 0)))


def _contact_torque_force(q, omega_body, b, params, grip, vcx, vcy,
                          consts=None, load=1.0):
    """Gravity-pivot + Coulomb contact-friction + drilling + aerodynamic
    drag torque (body frame), AND the same Coulomb friction force (world
    frame, horizontal) — the unified tip-contact model (Phase B, 2026-07-19,
    scalar port of the gated sim/tipcontact.py). Returns
    (tau_body, fx, fy, slip_mag). Previously this function (as
    _rotational_torque) computed the friction force and DISCARDED it after
    taking its torque, while COM travel came from a separately hand-tuned
    drive channel; now the caller integrates the force into the vx_drv
    channel — one law, both effects.

    Slip is the FULL contact-point slip: (vcx, vcy) is the body's total COM
    velocity (imp+drv+grv summed), frozen at substep start (constant across
    RK4 stages, like grip), plus omega x r_contact — the v_com term is what
    makes rolling self-limiting (total velocity at rolling speed -> zero
    slip -> zero force), replacing the old hand-built rolling-ceiling
    throttle+clamp. Slip is horizontally projected (the ground constraint
    cancels the vertical component; matches tipcontact.contact_slip_world).

    The drilling term — (2/3)*mu*N*a_eff, the uniform-pressure patch
    integral over a_eff = max(0, r_flat - r_curv*sin(lean)) — is what makes
    an exactly-upright flat tip's spin-down well-posed and fast while an
    ideal point spins near-forever; it replaced nothing (the old model had
    no upright drain at all beyond aero).

    `grip` is the tilt-alignment factor already computed in step 0
    (contact_tilt_factor) — shared so a top fighting the slope loses
    traction here too. It scales the friction/drilling normal force N (the
    traction terms); the gravity-pivot torque keeps the full ground
    reaction ~m*g (a misaligned patch skates — it doesn't stop holding the
    body up). Takes q/omega_body as explicit arguments (not read off `b`)
    so RK4's intermediate stages get correctly-updated torques, not just
    the value from the start of the substep.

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
    (this function is what's actually called up to 4x per RK4 substep).

    2026-08-05 adds three opt-in, default-off mechanisms, each a no-op at its
    default so the whole function stays byte-identical to the previous model
    out of the box: SLOPE_CONTACT_FRAME (solve contact against the local dish
    normal instead of the world vertical — see surface_normal and
    docs/handoffs/2026-08-05-slope-contact-frame-measurements.md for why it
    ships off), C_ROLL (traverse/rolling resistance, both the spin-axis
    torque and its translational counterpart) and D_RIM_MM (compliant-rim
    patch). All three are parity-gated against tipcontact.py by
    score_tipcontact crit8, which now sweeps every (c_roll, d_rim) corner.

    `load` (Phase 1, 2026-08-05) is the constraint-derived normal-force load
    factor from surface_load_factor() — N / (m*g*cos(slope)). It multiplies
    BOTH the ground-reaction force whose torque produces precession AND the
    traction N, because there is exactly one normal force and both terms are
    it. Default 1.0 = the previous quasi-static assumption, bit-identical
    (multiplying by 1.0 is exact, signed zeros included), which is what every
    external caller and LOAD_TRANSFER=0 get."""
    G, LAMBDA, A_PATCH_MAX, K_DRAG, C_ROLL, D_RIM, SLOPE_FRAME = (
        consts if consts is not None else _tip_consts(params))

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

    # rot_fwd(v) = R @ v (body->world), rot_inv(v) = R.T @ v (world->body).
    # Both were local closures until 2026-08-04; they are now inlined at
    # each of the four use sites below. This function runs up to 4x per RK4
    # substep (~1.2M calls in a 20 s two-body battle), so two closure
    # allocations plus 4 Python-level calls per invocation cost real time.
    # The arithmetic is unchanged, expression for expression, so output
    # stays bit-identical (verified by trajectory hash across 6 scenarios).
    # Measured with the _tip_consts hoist together: ~1.07x overall. cProfile
    # suggested ~19% for the pair; its per-call overhead inflates the
    # apparent cost of many-small-calls functions, so treat that as a
    # ceiling, not an estimate.
    # --- local surface frame (step 2, 2026-08-05) --------------------------
    # "Down" for the contact solve is INTO the stadium surface, not along the
    # world vertical. On a flat floor (box stadium, the bowl's exact centre,
    # a zero-slope config) surface_normal returns exactly (0,0,1) and every
    # branch below collapses to the pre-step-2 arithmetic, expression for
    # expression — so flat-ground output stays bit-identical and
    # score_tipcontact's parity criterion (which probes at the origin) is
    # untouched. On a real slope the body-frame down vector tilts with the
    # dish, which is the whole point: a gyroscopically UPRIGHT top sitting on
    # a slope then reads as leaned by the slope angle relative to its own
    # contact plane, so the exact facet+cap solve puts its contact on the
    # facet RIM (offset r_flat, downhill) instead of flat-on at the facet
    # centre. That rim contact is what drives it around the stadium like a
    # wheel, and (with c_roll > 0) what gives traverse resistance a lever to
    # act on. See surface_normal() and the 2026-08-05 handoff §3.
    nx, ny, nz = (surface_normal(b.x, b.y, params) if SLOPE_FRAME
                  else (0.0, 0.0, 1.0))
    if nz >= 1.0:
        down_body = None
        fg_c = -b.mass * G * load
        # NOTE: written out in full rather than algebraically reduced to
        # (r20*fg_c, r21*fg_c, r22*fg_c). At q = identity — every launch
        # frame — r20 is +0.0, so the reduced form yields -0.0 where this
        # summed form yields +0.0. Keep the zero terms: this is a pure perf
        # refactor and the sign of zero is observable in the serialized
        # trajectory.
        Fg_body = (r00 * 0.0 + r10 * 0.0 + r20 * fg_c,
                   r01 * 0.0 + r11 * 0.0 + r21 * fg_c,
                   r02 * 0.0 + r12 * 0.0 + r22 * fg_c)
    else:
        # world->body rotation of -n_hat: (R.T @ v)_i = r0i*vx+r1i*vy+r2i*vz
        db0 = -(r00 * nx + r10 * ny + r20 * nz)
        db1 = -(r01 * nx + r11 * ny + r21 * nz)
        db2 = -(r02 * nx + r12 * ny + r22 * nz)
        down_body = (db0, db1, db2)
        # The ground reaction balances only the NORMAL component of gravity,
        # m*g*cos(slope) = m*g*nz; gravity's along-slope component is the
        # in-plane pull the substep loop's step 2c already integrates into
        # the grounded velocity channel. Applying full m*g here as well would
        # double-count it. Same operand-order (negation) convention as the
        # flat branch: Fg_body points INTO the surface, and the cross below
        # takes tau = r_c x (-Fg_body) = Fg_body x r_c.
        n_g = b.mass * G * nz * load
        Fg_body = (n_g * db0, n_g * db1, n_g * db2)

    r_contact_body = _contact_point_body(q, b, params, down_body)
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

    N = b.mass * G * nz * load * grip
    ob0, ob1, ob2 = omega_body[0], omega_body[1], omega_body[2]
    omega_world = (r00 * ob0 + r01 * ob1 + r02 * ob2,
                   r10 * ob0 + r11 * ob1 + r12 * ob2,
                   r20 * ob0 + r21 * ob1 + r22 * ob2)
    rc0, rc1, rc2 = r_contact_body[0], r_contact_body[1], r_contact_body[2]
    r_contact_world = (r00 * rc0 + r01 * rc1 + r02 * rc2,
                       r10 * rc0 + r11 * rc1 + r12 * rc2,
                       r20 * rc0 + r21 * rc1 + r22 * rc2)
    vc = rb.cross3_s(omega_world, r_contact_world)
    # full slip = COM velocity + omega x r_c, projected onto the local
    # TANGENT PLANE (the surface constraint cancels the normal component, so
    # friction never works the normal channel — the slope-relative
    # generalization of the old horizontal projection). The COM velocity is
    # itself constrained to the surface, so its normal-direction component is
    # -(nx*vcx + ny*vcy)/nz, not zero. Contensou-coupled with the patch's
    # rotational slip: a fast-spinning patch is LUBRICATED laterally
    # (F ~ mu*N*|v|/(a_eff*w_n) for small slip), which is what lets flat tips
    # carry launch momentum instead of parking — and symmetrically fast
    # translation starves the drilling torque. Direct scalar port of
    # tipcontact.py's coupled law (KAPPA_TAU there); gated by
    # score_tipcontact crit8 parity + the coupling criterion.
    sx, sy = vcx + vc[0], vcy + vc[1]
    if down_body is None:
        sz = 0.0
        slip_mag = math.hypot(sx, sy)
        w_n = omega_world[2]
    else:
        sz = -(nx * vcx + ny * vcy) / nz + vc[2]
        s_n = sx * nx + sy * ny + sz * nz
        sx -= s_n * nx
        sy -= s_n * ny
        sz -= s_n * nz
        slip_mag = math.hypot(sx, sy, sz)
        # spin component about the CONTACT NORMAL — what the drilling torque
        # and the patch's rotational slip actually key on
        w_n = (omega_world[0] * nx + omega_world[1] * ny
               + omega_world[2] * nz)
    # flush-facet patch (tipcontact.patch_radius scalar port): the facet
    # only touches plane-on-plane within the elastic flush angle
    # (THETA_FLUSH); past it the contact is the bare rim point (a_eff=0,
    # plain point Coulomb — the flat tip's wheel drive). a_patch_max caps
    # at the elastic load-bearing patch (Hertzian, sub-mm) — a genuine
    # Phase-C calibration dial. `lean_here` is the SLOPE-RELATIVE lean (step
    # 2): flushness is a property of the tip against the surface it is
    # actually resting on, so an upright top out on the dish wall is NOT
    # flush and an oppositely-leaning one can be. On flat ground this is
    # acos(axis_world_z) exactly as before (r22 from the shared R terms, no
    # acos/sin round-trip needed).
    lean_here = math.acos(min(max(r22 if down_body is None else -down_body[2],
                                  -1.0), 1.0))
    if D_RIM > 0.0:
        # COMPLIANT rim (tipcontact.patch_radius's d_rim branch, 2026-08-05):
        # past flush the load rides an annular CRESCENT of radial width
        # d_rim/sin(lean) rather than a zero-area rim point, so the patch
        # thins like 1/sin(lean) but never vanishes — the Contensou
        # spin/slide coupling and the drilling drain survive at every lean
        # a real settled top actually holds. The flush angle becomes DERIVED
        # (sin(theta_f) = d_rim/r_flat) instead of the THETA_FLUSH magic
        # constant, and the branches meet continuously because
        # d_rim/sin(lean) >= r_flat exactly when lean <= theta_f.
        a0 = min(b.tip_r_flat, A_PATCH_MAX)
        s_lean = math.sin(min(lean_here, math.pi / 2.0))
        a_eff = a0 if s_lean <= 1e-12 else min(a0, D_RIM / s_lean)
        aw = a_eff * w_n
    elif lean_here >= 0.03:  # tipcontact.THETA_FLUSH
        a_eff = 0.0
        aw = 0.0
    else:
        a_eff = (min(b.tip_r_flat, A_PATCH_MAX)
                 * (1.0 - lean_here / 0.03))
        aw = a_eff * w_n
    denom = math.sqrt(slip_mag * slip_mag + aw * aw + LAMBDA * LAMBDA)
    coeff_f = -b.mu_tip * N / denom
    fx, fy = coeff_f * sx, coeff_f * sy
    # torque of the same (tangent-plane) force about the COM, world frame:
    # r_c x F. fz is exactly 0 on flat ground, so this reduces to the old
    # r_c x (fx, fy, 0) term for term.
    if down_body is None:
        tau_cx = -r_contact_world[2] * fy
        tau_cy = r_contact_world[2] * fx
        tau_cz = r_contact_world[0] * fy - r_contact_world[1] * fx
    else:
        fz = coeff_f * sz
        tau_cx = r_contact_world[1] * fz - r_contact_world[2] * fy
        tau_cy = r_contact_world[2] * fx - r_contact_world[0] * fz
        tau_cz = r_contact_world[0] * fy - r_contact_world[1] * fx

    # drilling (pivot) friction about the CONTACT NORMAL, starved by
    # translation slip (world z on flat ground)
    if a_eff > 0.0:
        KT = 2.15  # tipcontact.KAPPA_TAU (derived, not a dial)
        tau_drill = -(2.0 / 3.0) * b.mu_tip * N * a_eff * aw / math.sqrt(
            KT * KT * slip_mag * slip_mag + aw * aw + LAMBDA * LAMBDA)
        if down_body is None:
            tau_cz += tau_drill
        else:
            tau_cx += tau_drill * nx
            tau_cy += tau_drill * ny
            tau_cz += tau_drill * nz

    tau_contact = (r00 * tau_cx + r10 * tau_cy + r20 * tau_cz,
                   r01 * tau_cx + r11 * tau_cy + r21 * tau_cz,
                   r02 * tau_cx + r12 * tau_cy + r22 * tau_cz)

    # TRAVERSE (rolling/hysteresis) RESISTANCE about the BODY spin axis —
    # tipcontact.traverse_torque's scalar port (2026-08-05). Every other term
    # above dissipates through SLIP and so goes silent exactly at rolling; a
    # top riding its tip's rim finds that state and then coasts. Real rolling
    # is never free: the contact sweeps around the tip's contact circle of
    # radius a_c and each sweep loads/unloads the material irreversibly.
    # Constant-magnitude (independent of |w|), so spin-down is LINEAR — the
    # shape real decay has — and the a_c lever is what makes bit choice
    # load-bearing (a needle contacts on its axis, a_c ~ 0). Added AFTER the
    # world->body rotation because it acts about the body's own spin axis.
    if C_ROLL > 0.0:
        a_c = math.hypot(r_contact_body[0], r_contact_body[1])
        if a_c > 0.0:
            # linear taper through zero instead of a sign() discontinuity;
            # 1.0 = tipcontact.OMEGA_ROLL_REG (rad/s)
            ramp = ob2 / math.sqrt(ob2 * ob2 + 1.0)
            tau_contact = (tau_contact[0], tau_contact[1],
                           tau_contact[2] - C_ROLL * N * a_c * ramp)
        # ...and the translational half (tipcontact.traverse_force): the
        # contact also sweeps across the FLOOR, and the same hysteresis
        # costs the same energy per unit of contact travel. This is what
        # opposes the rim-contact Coulomb wheel drive — without it a body
        # on its tip's rim accelerates until slip reaches zero at
        # v = a_c*|w|, several times what the stadium can hold.
        # 5.0 = tipcontact.V_ROLL_REG_MM_S (mm/s).
        #
        # C_ROLL_T (Phase P, 2026-08-06): the floor-side coefficient is now
        # SPLIT from the tip-side one. Phase A's "one coefficient, two
        # channels, no second dial" was parsimony, and it is measurably
        # wrong: the tip-side sweep cycles the same small annulus of tip
        # material at the spin rate (fast, hot — the calibrated 0.085 spin
        # drain), while the floor-side sweep loads fresh floor material at
        # the travel rate, whose hysteresis is the ordinary rolling
        # resistance of hard plastic (~0.005). Charging translation at
        # 0.085 is an 833 mm/s^2 brake that measurably kills every orbit:
        # the flower excursion (1.42 -> 1.00, score_alignment crit 6), the
        # ball tip's coast, the needle's wander, and the moat orbit — the
        # 2026-08-06 pocket-park diagnosis. C_ROLL_T < 0 (the default)
        # preserves the legacy single-coefficient behaviour exactly.
        c_roll_t = _param(params, "C_ROLL_T", -1.0)
        if c_roll_t < 0.0:
            c_roll_t = C_ROLL
        if c_roll_t > 0.0:
            vc_mag2 = vcx * vcx + vcy * vcy
            k_roll = -c_roll_t * N / math.sqrt(vc_mag2 + 25.0)
            fx += k_roll * vcx
            fy += k_roll * vcy

    omega_mag = rb.norm3_s(omega_body)
    coeff = -K_DRAG * b.k_drag_scale * b.I_spin * omega_mag
    tau_aero = tuple(coeff * w for w in omega_body)

    tau = tuple(g + c + a for g, c, a in
                zip(tau_gravity, tau_contact, tau_aero))
    return tau, fx, fy, slip_mag


def _rotational_torque(q, omega_body, b, params, grip, vcx=0.0, vcy=0.0,
                       load=1.0):
    """Back-compat wrapper (torque only) — external callers (score gates,
    e.g. score_airtime's torque-free-flight criterion) call this; the
    battle substep loop uses _contact_torque_force directly to harvest the
    friction force alongside the torque."""
    return _contact_torque_force(q, omega_body, b, params, grip, vcx, vcy,
                                 None, load)[0]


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
    # Phase B (2026-07-19): relative velocity reads the TOTAL closing speed
    # (all three channels), not just the impulse channel — under the unified
    # contact model the grounded channel (friction-driven travel + dish
    # orbit) is real momentum, and an attacker ramming at grounded speed
    # must land a real impulse, not a silent de-penetration. The impulse is
    # still WRITTEN to vx_imp only (knockback semantics unchanged); the
    # post-impulse total normal velocity separates, so J doesn't re-fire.
    # Same precedent as the wall strike, which always read combined radial v.
    rvx = (b2.vx_imp + b2.vx_drv + b2.vx_grv) - (b1.vx_imp + b1.vx_drv + b1.vx_grv)
    rvy = (b2.vy_imp + b2.vy_drv + b2.vy_grv) - (b1.vy_imp + b1.vy_drv + b1.vy_grv)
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
    # Phase B (2026-07-19): K_TIP_DRIVE / K_TIP_BITE / K_TIP_DAMP /
    # TIP_DRIVE_BIAS_RAD / TIP_SAT_* / K_TIP_TORQUE are no longer read —
    # the drive channel is fed by the unified contact model's friction
    # force (_contact_torque_force). The params entries stay defined until
    # the B4 tuning-surface cleanup so saved tuning configs keep loading.
    G = _param(params, "G_MM_S2", 9806.65)
    K_IMP_DAMP = _param(params, "K_IMP_DAMP", 1.5)
    K_WALL = _param(params, "K_WALL", 400.0)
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
    grv_decay = math.exp(-K_GRV_DAMP * dt_sub)

    ROT_CAP_RAD_SINGLE = math.radians(_param(params, "SPIN_ROT_MAX_DEG_SINGLE", 10.0))
    N_SUB_SPIN_MAX = int(_param(params, "N_SUB_SPIN_MAX", 2000))
    # Run-constant params for the per-substep torque hot path, resolved once
    # (see _tip_consts) instead of via getattr on every one of the ~1.2M
    # _contact_torque_force calls a 20 s two-body battle makes.
    tip_consts = _tip_consts(params)
    # traverse resistance contributes a second dissipative channel to the
    # contact force; the dead-beat clamp below widens only when it is on, so
    # c_roll = 0 stays bit-identical to the pre-2026-08-05 model.
    c_roll_on = tip_consts[4] > 0.0

    # Return-rail gear band (Phase P / roadmap 2c, 2026-08-06) — the toothed
    # guide running around the inner face of the boundary wall, meshing with
    # the perimeter gear teeth every bit carries. Mechanically a rack-and-
    # pinion: engagement couples tangential COM velocity to spin through the
    # no-slip mesh constraint g = v_t + rho*w3 (rho = bit gear pitch radius),
    # relaxed by a tangential force F_t = -k*m*g (capped) whose exact spin
    # reaction tau3 = F_t*rho makes the pair dissipative by construction
    # (P = F_t*g <= 0) and converts spin into travel at the mesh — the real
    # stadium's documented accelerate-on-contact behaviour, and the mechanism
    # that keeps the outer band from being a park trap. RAIL_R_MM = 0.0 (the
    # default) disables the whole block: default-off staging, bit-identical.
    RAIL_R_MM = _param(params, "RAIL_R_MM", 0.0)
    RAIL_GEAR_R_MM = _param(params, "RAIL_GEAR_R_MM", 5.0)
    RAIL_K_MESH = _param(params, "RAIL_K_MESH", 40.0)
    RAIL_FMAX_G = _param(params, "RAIL_FMAX_G", 3.0)
    RAIL_RAMP_MM = _param(params, "RAIL_RAMP_MM", 2.0)
    RAIL_ACC_CAP = RAIL_FMAX_G * _param(params, "G_MM_S2", 9806.65)
    rail_on = RAIL_R_MM > 0.0 and RAIL_GEAR_R_MM > 0.0
    # Phase 1 (2026-08-05): constraint-derived normal force instead of the
    # quasi-static m*g*cos(slope) x contact_tilt_factor grip heuristic.
    LOAD_TRANSFER = bool(_param(params, "LOAD_TRANSFER", 0))
    # Phase 2 (2026-08-05): exact constrained radial dynamics, and the
    # surface substep gate it needs (see frame_n_sub).
    SURFACE_CONSTRAINT = bool(_param(params, "SURFACE_CONSTRAINT", 0))
    SURF_CURV_MAX_PER_SUB = _param(params, "SURF_CURV_MAX_PER_SUB", 0.001)
    N_SUB_SURF_MAX = int(_param(params, "N_SUB_SURF_MAX", 4000))

    def frame_n_sub(live):
        """Substeps for this frame: the looser of three independent gates.
        Spin gate (rigidbody.py's Euler-equations stiffness, fires on spin
        magnitude ALONE — an isolated high-spin body gets refinement too,
        unlike before), SURFACE gate (below), OR contact gate (contour-
        sampling aliasing, only fires when some live pair could touch
        within the frame)."""
        spin_max = max((np.max(np.abs(b.omega_body)) for b in live), default=0.0)
        n_spin = int(math.ceil(DT * spin_max / ROT_CAP_RAD_SINGLE)) if spin_max > 0 else 1
        n_spin = max(n_sub_base, min(n_spin, N_SUB_SPIN_MAX))

        # Surface gate (Phase 2, 2026-08-05). The exact constraint terms are
        # VELOCITY-dependent, so unlike the old position-only gravity pull
        # (which semi-implicit Euler integrates symplectically — measured
        # energy drift 4e-4 over 4 s) they carry genuine first-order energy
        # error, and it scales with how fast the surface bends underneath the
        # body. Measured on a 83deg wall band: 14.2% energy loss per 4 s at
        # the spin gate's own 2.08e-4 s substep, halving cleanly with each
        # halving of dt. The loss direction is benign (an integrator that
        # dissipates, never one that manufactures energy) but 14% is not a
        # usable wall.
        #
        # Bound the CHANGE IN SURFACE SLOPE a body crosses per substep,
        # |z''*rdot|*dt_sub, which is the stiffness that actually drives the
        # error. Only active with SURFACE_CONSTRAINT on — with it off the
        # in-plane pull is a pure position-dependent force with no z'' term
        # at all, so the gate would be refining against a stiffness that is
        # not there, and defaults stay bit-identical.
        if SURFACE_CONSTRAINT:
            rate = 0.0
            for b in live:
                r = math.hypot(b.x, b.y)
                if r <= 1e-9:
                    continue
                rdot = ((b.vx_imp + b.vx_drv + b.vx_grv) * b.x
                        + (b.vy_imp + b.vy_drv + b.vy_grv) * b.y) / r
                rate = max(rate, abs(dish_curvature(r, params) * rdot))
            if rate > 0.0:
                n_surf = int(math.ceil(DT * rate / SURF_CURV_MAX_PER_SUB))
                n_spin = max(n_spin, min(n_surf, N_SUB_SURF_MAX))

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
        """Effective contact lever [mm], exact facet+cap solve (Phase B):
        below the facet half-angle the tip rides its facet RIM (offset
        r_flat — a flat tip tips onto its edge); above it the spherical
        zone (r_curv*sin(lean)). max(...) replaces the old min(...)+LEAN_0
        heuristic — see _contact_point_body's docstring."""
        if b.lean < b.tip_alpha_f:
            return b.tip_r_flat
        return b.tip_r_curv * math.sin(min(b.lean, math.pi / 2.0))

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

                # Total COM velocity, frozen at substep start (constant
                # across the RK4 stages, like grip/load) — feeds the
                # full-slip term in the contact law and the constraint-
                # derived normal force below.
                vcx = b.vx_imp + b.vx_drv + b.vx_grv
                vcy = b.vy_imp + b.vy_drv + b.vy_grv

                # 0. contact normal force. Two mutually exclusive models:
                #
                #    LOAD_TRANSFER = 0 (pre-Phase-1): quasi-static N =
                #    m*g*cos(slope), modulated by contact_tilt_factor's GRIP
                #    heuristic — a top whose lean fails to track
                #    K_SURF_TILT*atan(slope) loses traction. That reference
                #    angle was an ASSERTION about the top's attitude; nothing
                #    in the dynamics ever made it true.
                #
                #    LOAD_TRANSFER = 1 (Phase 1, 2026-08-05): N comes from the
                #    surface constraint itself (surface_load_factor) — the COM
                #    is slaved to dish_height(r), so crossing curved ground at
                #    speed genuinely loads the contact harder. No attitude
                #    assertion anywhere, so grip is identically 1 and
                #    K_SURF_TILT drops out of the dynamics entirely.
                #
                #    Both feed the SAME single N (traction AND the ground
                #    reaction whose torque precesses the body) — grip*load is
                #    one product, so exactly one of the two factors is ever
                #    not 1.0. Forced to 0 while airborne (Phase 2) — nothing
                #    to grip mid-flight — which automatically zeroes both the
                #    Coulomb friction force AND its torque with no separate
                #    gate needed at either site.
                r0 = math.hypot(b.x, b.y)
                if b.airborne:
                    grip, load = 0.0, 1.0
                elif LOAD_TRANSFER:
                    grip, load = 1.0, surface_load_factor(b, params, vcx, vcy)
                else:
                    grip, load = contact_tilt_factor(b, r0, params), 1.0

                # 1+2. rigid-body rotational update: gravity-pivot + Coulomb
                #    contact-friction + drilling torque (see
                #    _contact_torque_force), RK4-integrated through Euler's
                #    equations — replaces the old split of quadratic/Coulomb
                #    spin decay (step 1) and the wobble-oscillator lean
                #    update (step 2) with one physically-grounded
                #    mechanism. Uses
                #    rigidbody.py's scalar rotation-only fast path (not the
                #    generic numpy state-vector API) — this call runs up to
                #    4x per substep, tens of thousands of times per battle,
                #    and battle.py never uses rk4_step's translational DOF
                #    (position/velocity are tracked separately below via
                #    vx_imp/vx_drv/vx_grv) — see rigidbody.py's scalar-path
                #    docstring for the ~10x measured speedup this buys back.
                # fcell captures the friction force + slip magnitude from the
                # FIRST torque evaluation (RK4's k1 runs at exactly this
                # substep-start state; see rigidbody.rk4_step_rotation —
                # deriv(q, omega) is called first), so the translation update
                # below gets the substep-start force with zero extra
                # evaluations. vcx/vcy were frozen above, before the normal
                # force that consumes them.
                fcell = [0.0, 0.0, 0.0, False]

                def _torque_fn(q_t, w_t, _b=b, _params=params, _grip=grip,
                               _vcx=vcx, _vcy=vcy, _fc=fcell,
                               _consts=tip_consts, _load=load):
                    tau, fx, fy, slip = _contact_torque_force(
                        q_t, w_t, _b, _params, _grip, _vcx, _vcy, _consts,
                        _load)
                    if not _fc[3]:
                        _fc[0], _fc[1], _fc[2], _fc[3] = fx, fy, slip, True
                    return tau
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

                # 2b. tip-contact friction force -> translation (Phase B,
                #     2026-07-19, the unified model): the SAME Coulomb force
                #     whose torque the RK4 integration above already applied
                #     now also pushes the COM — previously computed and
                #     DISCARDED while a hand-tuned drive channel (K_TIP_DRIVE
                #     saturation curves, per-tip-type TIP_SAT constants, an
                #     outward-bias steering term, a bite climb term, and a
                #     hard rolling-ceiling clamp) drove translation instead.
                #     All of that is retired: travel direction/magnitude/
                #     ceiling now EMERGE from slip geometry (a leaned top's
                #     contact point slips azimuthally -> friction pushes
                #     tangentially; at rolling speed slip -> 0 -> force -> 0).
                #     K_TIP_COUPLE (module const) exists ONLY for gate
                #     self-tests to sever the force->translation coupling;
                #     any value != 1.0 breaks energy honesty (torque without
                #     its reaction force), so it must never ship tuned.
                #
                #     Impulse-limited clamp: explicit Euler on the
                #     regularized-stick law is only conditionally stable
                #     (rate mu*N/(m*LAMBDA) ~ 265/s at mu=0.135, ~1570/s at
                #     the tuning catalog's mu=0.8 max, vs the 4 ms base
                #     substep) — capping |dv| at the substep-start slip
                #     magnitude lands slip at 0 instead of overshooting
                #     (dead-beat, one-sided, dissipative: it can only remove
                #     energy relative to the unclamped step, so every
                #     energy-honesty gate stays valid at ANY tuned mu).
                #     Recomputed per-substep from dt_sub (which changes with
                #     the contact/spin gates), never cached.
                fx, fy, slip0 = fcell[0], fcell[1], fcell[2]
                dvx = fx / b.mass * dt_sub * K_TIP_COUPLE
                dvy = fy / b.mass * dt_sub * K_TIP_COUPLE
                dv_mag = math.hypot(dvx, dvy)
                # dead-beat cap: the friction half can at most null the slip,
                # the traverse-resistance half at most null the COM velocity
                # (2026-08-05 — the traverse term is the second dissipative
                # channel in this force, with its own zero-crossing scale).
                # Their sum is the largest |dv| that stays one-sided, so the
                # clamp remains purely dissipative relative to the unclamped
                # step at any tuned mu / c_roll.
                dv_cap = (slip0 + math.hypot(vcx, vcy) if c_roll_on
                          else slip0)
                if dv_mag > dv_cap and dv_mag > 1e-12:
                    s_clamp = dv_cap / dv_mag
                    dvx *= s_clamp
                    dvy *= s_clamp
                b.vx_drv += dvx
                b.vy_drv += dvy

                # 2c. stadium: the surface constraint's in-plane radial
                #     acceleration along e_r (see surface_radial_accel —
                #     gravity's along-slope pull, plus, with
                #     SURFACE_CONSTRAINT = 1, the radial effective mass and
                #     wall-curvature terms that make a steep wall contain).
                #     This is
                #     what curves tangential speed into an orbit: a body
                #     circling where v_tan^2/r = a_g stays. Phase B: applied
                #     to the SAME grounded-velocity channel the friction
                #     force feeds (vx_drv), not a separate vx_grv — with the
                #     unified contact model, translation on the ground is
                #     ONE momentum. Keeping the split produced a measured
                #     standoff: friction walked the drive channel outward
                #     while the dish pulled its own channel inward, each
                #     integrating ~80 mm/s in opposite directions with the
                #     SUM parked near zero and slip (hence spin drain)
                #     pinned at maximum forever. K_GRV_DAMP's rolling-
                #     resistance decay now damps the whole grounded channel
                #     (physically: rolling resistance acts on motion, not on
                #     a bookkeeping split; the dial's meaning is unchanged).
                #     vx_grv/vy_grv stay as dead fields emitted as 0.0 so
                #     the vgx/vgy schema keys survive. Suspended entirely
                #     while airborne (Phase 2): the pull models a surface-
                #     constraint reaction, and the decay is floor friction.
                if not b.airborne:
                    r = math.hypot(b.x, b.y)
                    if r > 1e-9:
                        ex, ey = b.x / r, b.y / r
                        # The constraint terms read the body's CURRENT total
                        # in-plane velocity (2a/2b have already run this
                        # substep), decomposed radial/tangential. With
                        # SURFACE_CONSTRAINT = 0 neither is read and this is
                        # dead arithmetic on the same expression as before.
                        tvx = b.vx_imp + b.vx_drv + b.vx_grv
                        tvy = b.vy_imp + b.vy_drv + b.vy_grv
                        a_g = surface_radial_accel(
                            r, tvx * ex + tvy * ey, -tvx * ey + tvy * ex, params)
                        b.vx_drv += a_g * ex * dt_sub
                        b.vy_drv += a_g * ey * dt_sub
                    b.vx_drv *= grv_decay
                    b.vy_drv *= grv_decay

                # 2c-rail. return-rail gear band (see the RAIL_* hoist above):
                #     grounded bodies whose gear perimeter reaches the rail
                #     face engage the rack-and-pinion mesh. Applied with a
                #     dead-beat cap on the constraint g = v_t + rho*w3 (the
                #     explicit-Euler step may move g toward 0 but never
                #     through it), so the step is dissipative at any tuned
                #     RAIL_K_MESH, same convention as the tip-friction clamp
                #     in 2b.
                if rail_on and not b.airborne:
                    r_rail = math.hypot(b.x, b.y)
                    eng = ((r_rail - (RAIL_R_MM - RAIL_GEAR_R_MM))
                           / max(RAIL_RAMP_MM, 1e-6))
                    if eng > 0.0 and r_rail > 1e-9:
                        if eng > 1.0:
                            eng = 1.0
                        tx_r, ty_r = -b.y / r_rail, b.x / r_rail
                        v_t = ((b.vx_imp + b.vx_drv + b.vx_grv) * tx_r
                               + (b.vy_imp + b.vy_drv + b.vy_grv) * ty_r)
                        g_mesh = v_t + RAIL_GEAR_R_MM * b.spin
                        acc = -RAIL_K_MESH * g_mesh * eng
                        if acc > RAIL_ACC_CAP:
                            acc = RAIL_ACC_CAP
                        elif acc < -RAIL_ACC_CAP:
                            acc = -RAIL_ACC_CAP
                        dv_t = acc * dt_sub
                        dw3 = (acc * b.mass * RAIL_GEAR_R_MM / b.I_spin
                               * dt_sub * RAIL_SPIN_COUPLE)
                        # dead-beat: |delta g| <= |g|
                        dg = dv_t + RAIL_GEAR_R_MM * dw3
                        if abs(dg) > abs(g_mesh) and abs(dg) > 1e-12:
                            s_rail = abs(g_mesh) / abs(dg)
                            dv_t *= s_rail
                            dw3 *= s_rail
                        b.vx_drv += dv_t * tx_r
                        b.vy_drv += dv_t * ty_r
                        # spin pays through the mesh reaction — the same
                        # legacy scalar-spin mutation channel wall scrub and
                        # spin-steal use; the pre-integration sync
                        # (b.omega_body[2] = b.spin) pulls it into the
                        # quaternion state next substep.
                        b.spin += dw3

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
                # RETIRED (Phase B, 2026-07-19): the legacy K_TIP_TORQUE
                # drain proxy. Kept as a key (0.0) for one release so old
                # replay tooling doesn't KeyError; scorers use
                # tip_drain_max below instead.
                "alpha_tip_coeff": 0.0,
                # Upper bound on tip-contact spin deceleration [rad/s^2] at
                # full grip: sliding-friction torque about the spin axis is
                # <= mu*N*a_max (a_max = the largest playable contact
                # lever, max(r_flat, r_curv*sin(LEAN_TOPPLE))), drilling
                # adds <= (2/3)*mu*N*r_flat. Scorers use this to build a
                # worst-case no-contact decay baseline (score_collision's
                # steal-honesty floor) without needing formula parity with
                # the engine's per-step lean-dependent drain.
                "tip_drain_max": (b.mu_tip * b.mass * G
                                  * (max(b.tip_r_flat,
                                         b.tip_r_curv * math.sin(LEAN_TOPPLE))
                                     + (2.0 / 3.0) * b.tip_r_flat)
                                  / b.I_spin),
                "tip_r_flat_mm": b.tip_r_flat,
                "tip_r_curv_mm": b.tip_r_curv,
                "mu_tip": b.mu_tip,
                # COM height above the tip contact when upright [mm] —
                # telemetry.mech_energy's lean-PE term needs it (Phase B:
                # lean now swings widely, so the COM's lean-dependent
                # height is real, accountable energy).
                "com_h_mm": max(b.com_hr * b.r_max, 1e-6),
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
