"""sim/tipcontact.py — unified tip-contact model (Phase A of the tip-physics
initiative).

ONE friction law at a geometrically exact contact point, applied to BOTH the
center of mass (translation) and rotation — replacing, eventually, battle.py's
split model where slip-Coulomb friction feeds only a torque and translation
comes from a separately hand-tuned "drive channel". This module is standalone
and game-agnostic (mirrors sim/rigidbody.py): pure functions, no params.py
dependency, caller supplies geometry / friction / regularization. It is gated
in isolation by sim/score_tipcontact.py against closed-form sphere and rolling
physics (docs/tipcontact-acceptance-criteria.md) before any game code uses it.

Model surface (a surface of revolution about the body symmetry axis):
  a flat circular FACET of radius r_flat (the contact patch a flat tip rides
  on), truncating a sphere of curvature radius r_curv whose center C sits on
  the axis; the surviving spherical ZONE continues outward/up from the facet
  rim. facet half-angle alpha_f = asin(r_flat / r_curv). A uniform sphere is
  the degenerate case r_curv=R, r_flat=0, com_h=R — so the sphere ladder in
  the gate validates the exact code path ball tips use.

Exact lowest-point contact solve (theta = lean angle of the body axis):
  theta <  alpha_f : contact at the downhill point of the facet RIM,
                     body frame (r_flat*cos(phi), r_flat*sin(phi), -com_h)
  theta >= alpha_f : contact on the zone at C + r_curv * down_body,
                     C_body = (0, 0, r_curv*cos(alpha_f) - com_h)
  theta >= lean_max: the body has rolled past the modeled surface (topple);
                     detecting/terminating is the CALLER's job — the force
                     function stays total and well-defined.
The contact point is C0-continuous and the COM height h(theta) is
C1-continuous across theta = alpha_f (verified in the acceptance doc). Note
this exact solve gives a horizontal contact offset max(r_flat,
r_curv*sin(theta)) — battle.py's heuristic uses min(...), which corresponds
to a different surface; see the acceptance doc's Phase-B notes.

Forces/torques (all derived — zero tuned gains):
  * quasi-static normal force N = m*g at the contact point (flat infinite
    ground plane, contact maintained kinematically; z_com is SLAVED to
    h(theta), never integrated — liftoff/bounce out of scope in Phase A)
  * normal-reaction pivot torque  tau_N = r_c x (N z_hat)   (about the COM;
    same operand-order convention as battle.py's 2026-07-13 gravity-pivot fix)
  * regularized Coulomb sliding friction from the FULL slip velocity
        v_slip = (vx, vy, 0) + omega_world x r_c_world   (horizontal proj.)
        F = -mu * N * v_slip / sqrt(|v_slip|^2 + lam^2)
    applied to the COM (force_world) AND as a torque (r_c x F). The v_com
    term is what battle.py's rotational path omits — without it a sliding,
    non-spinning body would slide forever.
  * COUPLED spin/slide patch friction (Contensou effect; added 2026-07-19
    for Phase B after the pure point-Coulomb law measurably captured every
    battle top into the Euler-disk rolling-in-place attractor): a finite
    patch spinning fast cannot also grip laterally — rotational slip
    dominates every patch point, so the net lateral force degrades to
    ~mu*N*|v|/(a_eff*w_z) (viscous-weak, "a spinning patch is lubricated"),
    and symmetrically fast translation starves the drilling torque. Both
    channels share the patch slip scales through Pade-form saturations:
        F         = -mu*N * v_slip / sqrt(|v_slip|^2 + (a_eff*w_z)^2 + lam^2)
        tau_drill = -(2/3)*mu*N*a_eff * (a_eff*w_z)
                    / sqrt((KAPPA_TAU*|v_slip|)^2 + (a_eff*w_z)^2 + lam^2)
    with patch radius a_eff(theta) = max(0, r_flat - r_curv*sin(theta)) —
    r_flat when upright, tapering to 0 at the facet/cap transition. The
    exact limits are pinned to the true uniform-pressure patch integral
    (computed numerically in score_tipcontact's coupling criterion):
    lateral slope F -> mu*N*|v|/(a_eff*w_z) as v->0 (measured slope 0.995
    ~= 1, hence no kappa_F), F -> mu*N as v>>a_eff*w_z, drilling
    -> (2/3)*mu*N*a_eff exactly when v=0 (the upright spin-down ramp), and
    KAPPA_TAU (2.15, fitted) splits the difference on the drilling mid/tail (exact
    integral: 0.171*(3/2) of upright at v=a*w, ~0.246*a*w/v tail; the Pade
    forms sit within ~25% of the exact integral mid-range — acceptable for
    a law whose "exact" version already idealizes the pressure
    distribution). a_eff=0 (ideal point, ball/cap contact, spheres)
    reduces BOTH forms to the plain regularized point-Coulomb law — the
    whole sphere ladder is coupling-invariant by construction.

  * TRAVERSE (rolling) RESISTANCE (opt-in, c_roll > 0; added 2026-08-05):
    every term above dissipates through SLIP, so all of them go silent at
    rolling — and a top riding its tip's rim finds that rolling state and
    then coasts forever. Real rolling is never free: the contact sweeps
    around the tip's contact circle and each sweep loads/unloads the
    material irreversibly.
        tau_roll = -c_roll * N * a_c * w3/sqrt(w3^2 + OMEGA_ROLL_REG^2)
    with a_c = contact_offset_body. Constant-magnitude, so spin-down is
    LINEAR rather than an w^2 fast-drop-then-tail, and the a_c lever makes
    bit choice load-bearing. See traverse_torque for the full derivation.
    The SAME loss also acts on translation — the contact sweeps across the
    FLOOR as well as around the tip — so traverse_force adds
        F_roll = -c_roll * N * v_com/sqrt(|v_com|^2 + V_ROLL_REG^2)
    from the same coefficient and the same normal load. Charging only the
    rotational half leaves the rim-contact Coulomb WHEEL drive with nothing
    opposing it; see traverse_force for the measured consequence.

Known, documented approximations: the patch coupling reuses the RIM
contact point's slip as its translation measure (one contact point, not a
patch-integral solve); drilling and rim-sliding remain superposed rather
than solved as one elliptic integral. Gate margins absorb both.

Units (same as the rest of sim/): mm, grams, seconds, radians —
forces g*mm/s^2, torques g*mm^2/s^2, G_MM_S2 = 9806.65 mm/s^2.

State vector: rigidbody.py's 11-float [qw,qx,qy,qz, wx,wy,wz, x,y,vx,vy];
integrate with rigidbody.rk4_step using make_torque_force_fn(...).
"""
import math
from collections import namedtuple

import numpy as np

try:
    import rigidbody as rb
except ImportError:                                    # pragma: no cover
    from sim import rigidbody as rb

G_MM_S2 = 9806.65   # standard gravity, mm/s^2 (same value as params.G_MM_S2)

# Contensou-coupling Pade coefficient for the drilling torque's translation
# starvation (see module docstring): fitted against the numeric uniform-
# pressure patch integral (worst mid-range deviation 18% at 2.15, vs the
# force Pade's own 17% — score_tipcontact crit9 gates both at 20%). A
# derived constant, NOT a feel dial — do not tune.
KAPPA_TAU = 2.15

# Below this axis tilt the downhill azimuth phi is numerically meaningless
# (the world-down direction projects to ~nothing in the body xy-plane); fall
# back to on-axis contact. Only the facet-rim regime needs the guard — the
# cap-regime solve is well-defined at every orientation.
PHI_TILT_GUARD = 1e-7

# Traverse (rolling) resistance regularization: below this body-axis spin the
# resisting torque tapers linearly to zero instead of switching sign, so a
# near-stopped top does not chatter. rad/s.
OMEGA_ROLL_REG = 1.0

# Same regularization for the TRANSLATIONAL half of traverse resistance
# (traverse_force): below this COM speed the resisting force tapers to zero
# instead of switching sign. mm/s — the LAMBDA-scale analogue of
# OMEGA_ROLL_REG.
V_ROLL_REG_MM_S = 5.0

TipGeom = namedtuple("TipGeom", ["r_curv", "r_flat", "com_h", "lean_max"])
TipGeom.__doc__ = """Tip contact geometry (mm / rad), all caller-supplied:
  r_curv   - curvature radius of the tip's spherical zone (analyze.py's
             tip_r_curv_mm; a ball tip's ball radius, huge for flared tips)
  r_flat   - radius of the flat contact facet (analyze.py's tip_r_flat_mm;
             0 for an ideal point/ball)
  com_h    - COM height above the ground plane when upright (facet plane)
  lean_max - lean angle beyond which the modeled surface ends (topple);
             pi/2 for game tips, pi for a full sphere"""


def make_tip(r_curv, r_flat, com_h, lean_max=math.pi / 2):
    if r_flat > r_curv + 1e-12:
        raise ValueError("r_flat must be <= r_curv (facet truncates the sphere)")
    return TipGeom(float(r_curv), float(r_flat), float(com_h), float(lean_max))


def sphere_tip(radius):
    """A uniform sphere as the degenerate tip: contact solve is exact at every
    orientation (C coincides with the COM), so lean_max = pi."""
    return TipGeom(float(radius), 0.0, float(radius), math.pi)


def facet_half_angle(geom):
    """alpha_f = asin(r_flat / r_curv): lean angle of the facet-rim/zone
    transition. 0 for an untruncated cap (r_flat=0); pi/2 for a fully
    truncated hemisphere (r_flat == r_curv, a sharp-edged flat tip)."""
    if geom.r_curv <= 0.0:
        return 0.0
    return math.asin(min(max(geom.r_flat / geom.r_curv, 0.0), 1.0))


def lean_of(q):
    """Lean angle of the body symmetry axis from world vertical: acos(R33)."""
    w, x, y, z = q
    r33 = 1.0 - 2.0 * (x * x + y * y)
    return math.acos(min(max(r33, -1.0), 1.0))


def _down_body(R):
    """World down (0,0,-1) expressed in the body frame (= -3rd row of R)."""
    return np.array([-R[2, 0], -R[2, 1], -R[2, 2]])


def contact_point_body(q, geom):
    """Exact lowest world-frame point of the tip surface, in BODY frame
    coordinates relative to the COM. Two-regime solve per the module
    docstring; total for every orientation (callers police lean_max)."""
    R = rb.quat_to_rotmatrix(q)
    d = _down_body(R)
    alpha_f = facet_half_angle(geom)
    theta = math.acos(min(max(-d[2], -1.0), 1.0))     # lean angle
    if theta < alpha_f:
        # facet regime: downhill point of the facet rim
        sin_t = math.hypot(d[0], d[1])
        if sin_t < PHI_TILT_GUARD:
            return np.array([0.0, 0.0, -geom.com_h])
        return np.array([geom.r_flat * d[0] / sin_t,
                         geom.r_flat * d[1] / sin_t,
                         -geom.com_h])
    # cap regime: sphere-center + r_curv * down
    cz = geom.r_curv * math.cos(alpha_f) - geom.com_h
    return np.array([geom.r_curv * d[0],
                     geom.r_curv * d[1],
                     cz + geom.r_curv * d[2]])


def com_height(lean, geom):
    """COM height above the ground plane at lean angle theta (contact
    maintained). Piecewise C1: facet h = com_h*cos + r_flat*sin, cap
    h = r_curv - (r_curv*cos(alpha_f) - com_h)*cos."""
    alpha_f = facet_half_angle(geom)
    if lean < alpha_f:
        return geom.com_h * math.cos(lean) + geom.r_flat * math.sin(lean)
    cz = geom.r_curv * math.cos(alpha_f) - geom.com_h
    return geom.r_curv - cz * math.cos(lean)


THETA_FLUSH = 0.03  # rad — lean angle over which a rigid facet unloads onto
                    # its rim edge. A plane-on-plane contact only survives
                    # within the ELASTIC flattening angle (sink depth over
                    # patch radius, ~0.5-2 deg for plastic under ~0.5 N);
                    # past it the facet is geometrically OFF the floor and
                    # the contact is the rim POINT (full Coulomb wheel — no
                    # patch, no Contensou lubrication). The first version of
                    # this function tapered the patch over the whole facet
                    # half-angle (tens of degrees), which wrongly lubricated
                    # the leaned rim-wheel contact and killed the flat tip's
                    # self-drive entirely — see the acceptance doc changelog.


def patch_radius(lean, geom, a_patch_max=float("inf"), d_rim=0.0):
    """Effective spinning-patch radius: the flush facet (radius r_flat,
    optionally capped at the elastic load-bearing patch a_patch_max),
    unloading linearly onto the rim over THETA_FLUSH as the tip leans.
    Upright flat: full patch (drilling + Contensou lubrication). Leaned
    past ~2 deg: pure rim point (a_eff = 0 -> both coupled forms reduce to
    plain point Coulomb).

    a_patch_max (mm) caps at the ELASTIC patch: the geometric facet
    analyze.py measures is not what carries the weight — Hertzian
    flattening of a plastic tip under ~0.5 N is sub-millimetre. The default
    (inf = pure geometry) keeps every Phase A closed form intact; battle.py
    passes its tunable A_PATCH_MAX_MM (a genuine Phase-C calibration
    surface — real spin-decay measurements pin it).

    d_rim (mm, elastic indentation depth) opts in to a COMPLIANT rim. The
    default (0.0) is the rigid facet above: past THETA_FLUSH the patch is
    exactly zero. That rigid limit has two measured consequences, both
    wrong (2026-08-05 diagnosis):

      1. It removes the Contensou spin/slide coupling at the rim, since
         that coupling is carried entirely by a_eff. The real "burnout" a
         top shows at high rpm — spinning too fast to get traction — then
         cannot happen, and launch-transient drain is steep instead of
         gentle.
      2. Combined with slip going to zero at rolling, it leaves the model
         with NO dissipation at all on the rim.

    A real facet is compliant: the contact survives while the rim is within
    the indentation depth of the floor, so past flush the load is carried
    by an annular CRESCENT of radial width d_rim/sin(lean) — thinning like
    1/sin(lean) but never vanishing. With d_rim > 0 the flush angle is
    DERIVED (sin(theta_flush) = d_rim/r_flat) rather than the THETA_FLUSH
    magic constant, and the two branches meet continuously because
    d_rim/sin(lean) >= r_flat exactly when lean <= theta_flush."""
    if d_rim > 0.0:
        a0 = min(geom.r_flat, a_patch_max)
        s = math.sin(min(lean, math.pi / 2.0))
        return a0 if s <= 1e-12 else min(a0, d_rim / s)
    if lean >= THETA_FLUSH:
        return 0.0
    return min(geom.r_flat, a_patch_max) * (1.0 - lean / THETA_FLUSH)


def contact_offset_body(q, geom):
    """Horizontal distance from the spin axis to the contact point, in the
    BODY frame: r_flat in the facet regime, r_curv*sin(lean) in the cap
    regime. This is the radius of the circle the contact point traces over
    the tip's own surface as the body spins — the lever `traverse_torque`
    charges hysteresis against."""
    r_c = contact_point_body(q, geom)
    return math.hypot(r_c[0], r_c[1])


def traverse_torque(q, omega_body, geom, N, c_roll):
    """Traverse (rolling) resistance about the body spin axis [g*mm^2/s^2].

    The regularized Coulomb law above dissipates through SLIP, so it goes
    silent exactly at rolling — and a top riding the rim of its tip finds
    that rolling state and then coasts forever (measured: contact slip
    collapsing 3118 -> 2.8 mm/s, spin draining -0.1 rpm/s indefinitely with
    aero disabled). Real rolling is never free: the contact sweeps around
    the tip's contact circle of radius a_c = contact_offset_body, and each
    sweep loads and unloads the material, which is not reversible. That
    hysteresis is the dominant spin drain for a wide flat tip riding its
    rim, and it is the mechanism a bit-independent aerodynamic term was
    standing in for.

    Dissipated power = c_roll * N * (traverse speed) = c_roll*N*|w3|*a_c, so

        tau = -c_roll * N * a_c * sign(w3)

    is a CONSTANT-magnitude resisting torque, independent of |w|. Hence
    dw/dt = -c_roll*N*a_c/I3: a LINEAR spin-down, the shape real decay
    actually has (an w^2 aero law gives fast-drop-then-endless-tail
    instead). The lever a_c is what makes bit choice load-bearing: a needle
    contacts on its axis (a_c ~ 0, no traverse, spins near-forever) while a
    wide flat tip rides a millimetres-wide rim.

    c_roll is dimensionless (a hysteresis loss fraction) and DEFAULTS TO 0
    everywhere, exactly like a_patch_max defaults to pure geometry: every
    closed form the acceptance doc gates — the sphere ladder especially,
    where a_c = R*sin(theta) is nonzero at every lean — assumes ideal
    dissipationless rolling and must stay exact. Callers opt in."""
    if c_roll <= 0.0 or N <= 0.0:
        return 0.0
    w3 = omega_body[2]
    a_c = contact_offset_body(q, geom)
    if a_c <= 0.0:
        return 0.0
    # linear taper through zero instead of a sign() discontinuity
    ramp = w3 / math.sqrt(w3 * w3 + OMEGA_ROLL_REG * OMEGA_ROLL_REG)
    return -c_roll * N * a_c * ramp


def traverse_force(state, N, c_roll):
    """Translational half of traverse (rolling) resistance, world frame
    [g*mm/s^2]. Returns (Fx, Fy).

    COEFFICIENT SPLIT (Phase P, 2026-08-06): callers may pass a DIFFERENT
    (smaller) coefficient here than traverse_torque's — see
    tip_torque_force's c_roll_t argument. The module docstring's original
    "one coefficient, two channels, no second dial" was parsimony, and it
    is measurably wrong: the tip-side sweep cycles the same small annulus
    of tip material at the spin rate (the calibrated 0.085 spin drain),
    while the floor-side sweep loads fresh floor material at the travel
    rate — ordinary rolling resistance of hard plastic on hard plastic,
    ~0.005. Charging translation at 0.085 is an 833 mm/s^2 Coulomb brake
    that measurably kills every orbit (flower excursion 1.42 -> 1.00, ball
    coast, needle wander, moat orbit — the 2026-08-06 pocket-park
    diagnosis).

    traverse_torque above charges hysteresis for the contact sweeping around
    the TIP's own contact circle (travel rate |w3|*a_c). The contact ALSO
    sweeps across the FLOOR whenever the body translates (travel rate
    |v_com|), and the same material loading/unloading cycle costs the same
    energy per unit of contact travel. Charging only the rotational half is
    not a conservative simplification — it is an inconsistency with a
    measured consequence (2026-08-05): once the slope-relative contact frame
    puts an upright top on its tip's rim, the Coulomb force at that rim is a
    WHEEL drive with nothing at all opposing it, so the body accelerates
    until slip reaches zero at v = a_c*|w3| — 3.6 m/s for a 4.3 mm facet at
    8000 rpm, roughly 4x what the stadium can hold. With this term the
    balance is real:

        mu*N*s/sqrt(s^2 + (a_eff*w)^2) = c_roll*N   (drive == resistance)

    which for a_eff ~ a_c gives an equilibrium travel speed
    v = a_c*w*(1 - k/sqrt(1-k^2)), k = c_roll/mu. Measured: the SAME
    c_roll ~ 0.085 that lands PagodaCalm's spin life on the owner-confirmed
    ~77 s target also lands its travel speed near 800 mm/s at 8000 rpm,
    which is the observed real-world scale for a wide flat bit. One
    coefficient, two channels, no second dial.

        F = -c_roll * N * v_com / sqrt(|v_com|^2 + V_ROLL_REG^2)

    Constant-magnitude (independent of speed) above the regularizer, the
    same shape as the rotational half, and DEFAULT-OFF at c_roll = 0."""
    if c_roll <= 0.0 or N <= 0.0:
        return np.array([0.0, 0.0])
    vx, vy = rb.vel_of(state)
    denom = math.sqrt(vx * vx + vy * vy
                      + V_ROLL_REG_MM_S * V_ROLL_REG_MM_S)
    k = -c_roll * N / denom
    return np.array([k * vx, k * vy])


def contact_slip_world(state, geom):
    """Slip velocity of the tip contact point over the ground, world frame,
    horizontal projection (the vertical component is cancelled by the ground
    constraint by construction, so friction never works the vertical
    channel). v_slip = (vx, vy, 0) + omega_world x r_c_world."""
    q = rb.q_of(state)
    R = rb.quat_to_rotmatrix(q)
    omega_world = R @ rb.omega_of(state)
    r_c_world = R @ contact_point_body(q, geom)
    vx, vy = rb.vel_of(state)
    v = np.cross(omega_world, r_c_world)
    return np.array([vx + v[0], vy + v[1], 0.0])


def tip_torque_force(state, I_diag, mass, geom, mu, lam, g=G_MM_S2,
                     a_patch_max=float("inf"), c_roll=0.0,
                     d_rim=0.0, c_roll_t=None):
    """Total contact torque (BODY frame, about the COM) and horizontal force
    (world frame, [Fx, Fy]) — the rigidbody.py torque_force_fn payload.
    Terms: normal pivot torque, sliding Coulomb friction (force AND torque),
    drilling friction, and (opt-in, c_roll>0) traverse resistance. All
    derived from (geom, mu, lam, g, c_roll); no tuned gains.

    c_roll_t (Phase P, 2026-08-06) is the SPLIT floor-side traverse
    coefficient fed to traverse_force; None (the default) preserves the
    legacy single-coefficient behaviour (c_roll_t = c_roll) exactly."""
    if c_roll_t is None:
        c_roll_t = c_roll
    q = rb.q_of(state)
    R = rb.quat_to_rotmatrix(q)
    omega_world = R @ rb.omega_of(state)
    r_c_world = R @ contact_point_body(q, geom)

    N = mass * g
    # normal-reaction pivot torque about the COM: r_c x (N z_hat)
    tau_world = np.array([r_c_world[1] * N, -r_c_world[0] * N, 0.0])

    # sliding friction from FULL slip (v_com included), Contensou-coupled
    # with the patch's rotational slip (a_eff*w_z lubricates translation)
    vx, vy = rb.vel_of(state)
    vc = np.cross(omega_world, r_c_world)
    sx, sy = vx + vc[0], vy + vc[1]
    slip2 = sx * sx + sy * sy
    a_eff = patch_radius(lean_of(q), geom, a_patch_max, d_rim)
    aw = a_eff * omega_world[2]
    denom = math.sqrt(slip2 + aw * aw + lam * lam)
    coeff = -mu * N / denom
    fx, fy = coeff * sx, coeff * sy
    # torque of the same force: r_c x F  (F horizontal)
    tau_world[0] += -r_c_world[2] * fy
    tau_world[1] += r_c_world[2] * fx
    tau_world[2] += r_c_world[0] * fy - r_c_world[1] * fx

    # drilling friction about world z, starved by translation slip
    if a_eff > 0.0:
        tau_world[2] += -(2.0 / 3.0) * mu * N * a_eff * aw / math.sqrt(
            KAPPA_TAU * KAPPA_TAU * slip2 + aw * aw + lam * lam)

    tau_body = R.T @ tau_world
    # traverse resistance acts about the BODY spin axis (the contact traces a
    # circle over the tip's own surface), so it is added after the rotation
    tau_body[2] += traverse_torque(q, rb.omega_of(state), geom, N, c_roll)
    # ...and its translational half opposes COM travel (the contact also
    # sweeps across the FLOOR). Split coefficient — see traverse_force.
    f_roll = traverse_force(state, N, c_roll_t)
    return tau_body, np.array([fx + f_roll[0], fy + f_roll[1]])


def make_torque_force_fn(geom, mu, lam, g=G_MM_S2, a_patch_max=float("inf"),
                         c_roll=0.0, d_rim=0.0, c_roll_t=None):
    """Closure with rigidbody.py's exact torque_force_fn signature, for
    rigidbody.rk4_step / integrate_step."""
    def torque_force_fn(state, I_diag, mass):
        return tip_torque_force(state, I_diag, mass, geom, mu, lam, g,
                                a_patch_max, c_roll, d_rim, c_roll_t)
    return torque_force_fn


def dissipation_power(state, I_diag, mass, geom, mu, lam, g=G_MM_S2,
                      a_patch_max=float("inf"), c_roll=0.0,
                     d_rim=0.0, c_roll_t=None):
    """Instantaneous power dissipated by friction (<= 0 always): sliding
    F . v_slip plus drilling tau_z * omega_z plus traverse resistance
    tau_roll * omega_3. Exported so the gate's energy
    ledger closes against the model's own accounting (the normal pivot torque
    is workless against the constraint: its rotational work is exactly
    -m*g*dh/dt, i.e. the PE exchange, in both contact regimes)."""
    q = rb.q_of(state)
    R = rb.quat_to_rotmatrix(q)
    omega_world = R @ rb.omega_of(state)
    r_c_world = R @ contact_point_body(q, geom)
    N = mass * g

    vx, vy = rb.vel_of(state)
    vc = np.cross(omega_world, r_c_world)
    sx, sy = vx + vc[0], vy + vc[1]
    s2 = sx * sx + sy * sy
    a_eff = patch_radius(lean_of(q), geom, a_patch_max, d_rim)
    wz = omega_world[2]
    aw = a_eff * wz
    p = -mu * N * s2 / math.sqrt(s2 + aw * aw + lam * lam)
    if a_eff > 0.0:
        p += -(2.0 / 3.0) * mu * N * a_eff * aw * wz / math.sqrt(
            KAPPA_TAU * KAPPA_TAU * s2 + aw * aw + lam * lam)
    omega_body = rb.omega_of(state)
    p += traverse_torque(q, omega_body, geom, N, c_roll) * omega_body[2]
    f_roll = traverse_force(state, N, c_roll if c_roll_t is None else c_roll_t)
    p += f_roll[0] * vx + f_roll[1] * vy
    return p


def mechanical_energy(state, I_diag, mass, geom, g=G_MM_S2):
    """KE_rot + KE_trans + m*g*h(lean): total mechanical energy under the
    ground constraint (z_com slaved to h; no independent vertical KE)."""
    omega = rb.omega_of(state)
    vx, vy = rb.vel_of(state)
    ke_rot = 0.5 * float(np.dot(omega * omega, np.asarray(I_diag, dtype=float)))
    ke_tr = 0.5 * mass * (vx * vx + vy * vy)
    pe = mass * g * com_height(lean_of(rb.q_of(state)), geom)
    return ke_rot + ke_tr + pe


def suggested_dt(mass, I_diag, geom, mu, lam, g=G_MM_S2, safety=0.25):
    """Stable RK4 step for the regularized-stick channel, the binding
    constraint (not accuracy): near sticking, slip decays at rate
    lambda_stick = mu*N*(1/m + a_max^2/I_min)/lam; RK4 needs
    lambda_stick*dt comfortably inside its stability interval."""
    a_max = max(geom.r_flat,
                geom.r_curv * math.sin(min(geom.lean_max, math.pi / 2)))
    i_min = float(np.min(np.asarray(I_diag, dtype=float)))
    rate = mu * mass * g * (1.0 / mass + a_max * a_max / i_min) / lam
    return safety / rate if rate > 0.0 else 1e-3
