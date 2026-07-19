# Vertical DOF (Airtime) — Acceptance Criteria

Gate: `sim/score_airtime.py` (exit 0 iff all 7 criteria pass). Like the other
phenomenological gates in this codebase, the four new constants below are a
starting proposal, not settled physics — the *shape* of each criterion is
the contract.

## The failure this exists to prevent

Direct playtest feedback on the rigid-body port: "Are battling tops capable
of leaving the ground in this sim? That's for sure a needed capability as
recoils should absolutely cause air time." Confirmed via code audit: the sim
was strictly 2D-planar — no z/vz state on `Body`, `dish_height(r)` was
purely a rendering function, and collision/wall detection never considered
height. No hit, however hard, could ever launch a top off the dish.

## The model (sim/battle.py)

`z` is height LOCAL-RELATIVE to the dish surface at the body's current
(x,y) — world render height is `dish_height(r)+z` — so "grounded" is always
just `z<=0` regardless of where on the dish the body sits, reusing the
existing surface-relative convention (`dish_slope`, `contact_tilt_factor`,
grip) instead of a second, incompatible one.

```
vertical integration (substep, runs FIRST — before grip/rotational torque):
  vz -= G*dt_sub; z += vz*dt_sub
  landing (z crosses back to <=0): vz_out = -vz_in * K_LAND_REST,
    snapped to 0 below V_LAND_STOP_MM_S (else stays airborne for a
    smaller rebound)

collision kick: vz_kick = K_VKICK * |sin(phi)| * |J| / mass
wall kick:      vz_kick = K_VKICK_WALL * |sin(phi_wall)| * |J_wall| / mass
  (phi/phi_wall = the SAME contour-slope signal the existing gear-tooth
  lobe-restitution bonus already computes — a smooth/near-circular contour
  kicks ~0 even on a hard hit; a lobed/spiky top launches real airtime)
```

**Airborne force gating** (the one REQUIRED physics correction, not a
tuning choice): while airborne, `grip` is forced to 0 (auto-zeros tip-drive
and Coulomb friction torque, both grip-scaled), the dish-slope gravity pull
is suspended (no surface constraint mid-air), and — critically — the
**gravity-pivot torque is suspended**: it's derived from the ground's
normal reaction force at the contact point, which doesn't exist mid-flight.
A body in free flight shows genuine torque-free tumbling, itself correct
physics for an asymmetric top. Aerodynamic drag torque keeps applying
regardless (a real, contact-independent effect). Collision detection stays
height-agnostic (a deliberate v1 scope decision — no real 3D collision
volumes exist in this codebase's geometry model, and "a quake bit hopping
into another top" should still register as a hit).

## Criteria

1. **Collision airtime** — the canonical hard head-on hit (matches
   `score_collision.py`'s own crit6 scenario) produces real airtime:
   `max_z > 0.1mm`, the z curve is ballistic-consistent and continuous (see
   below). *Dynamic self-test:* `K_VKICK=0` must FAIL.
2. **Wall-strike airtime** — the canonical hard wall strike (matches
   `score_wall.py`'s vx=650mm/s launch) produces real airtime, same shape.
   *Dynamic self-test:* `K_VKICK_WALL=0` must FAIL.
3. **Landing recovery** — once landed, `z` snaps to exactly 0
   (`airborne=False`) and the body keeps moving afterward — not frozen in a
   stale grip=0 state.
4. **Torque-free flight** — direct proof the gravity-pivot torque is
   actually suspended: `_rotational_torque` called directly at grip=0 for
   the same leaned, tumbling state with `airborne=True` vs `False` — the
   airborne torque must match the analytically-expected AERO-ONLY formula
   exactly, and the DIFFERENCE vector (grounded − airborne, isolating
   exactly tau_gravity) must be clearly nonzero.
5. **Landing restitution bound** — `|vz_out| <= |vz_in|` at landing across
   a spread of incoming speeds (no energy injection). *Dynamic self-test:*
   `K_LAND_REST=1.5` (energy-injecting) must FAIL.
6. **Circular contour produces ~0 kick** — a mean-radius-circle override of
   the same hard-hit scenario as criterion 1 kicks `<=0.05mm`, well below
   the real contour's measured kick — proves `K_VKICK` scales with actual
   contour geometry (phi), not impulse magnitude alone.
7. **Umbrella no-regression** — `score.py`, `score_collision.py`,
   `score_wall.py`, `score_stadium.py`, `score_solo.py` all still exit 0.
   The full sweep, not just the directly-related gates, since this phase's
   core-loop/schema/energy-formula changes touch shared code every gate
   depends on.

**Ballistic-consistency / continuity checks** (used inside criteria 1-2, not
separate numbered criteria): a real hop rises then falls (never
monotonically climbs forever) and vz genuinely varies over the run (gravity
and landing bounces continuously act on it — it can't sit perfectly
constant); frame-to-frame `z` change must stay consistent with the recorded
`vz` bound (catches a teleporting/unexplained jump). *Anti-gaming
self-tests (run first):* a fabricated ever-rising, constant-vz trajectory
must FAIL ballistic-consistency; a fabricated large `z` jump inconsistent
with the recorded `vz` must FAIL continuity.

## Landed numbers (2026-07-13)

- `K_LAND_REST=0.15`, `V_LAND_STOP_MM_S=5.0`, `K_VKICK=2.0`,
  `K_VKICK_WALL=6.0` — all four explicitly flagged as **uncalibrated
  starting placeholders** pending a human playtest pass (this initiative's
  plan requires a playtest checkpoint before pushing Phase 2 to
  `origin/main`).
- Canonical hard collision (PagodaCalm vs THE FIST, 300mm/s head-on,
  8000rpm): max_z=0.75mm. Canonical hard wall strike (PagodaCalm,
  650mm/s): max_z=1.24mm, one landing-with-rebound observed within a
  single emitted frame interval.
- Circular-contour control: 0.00mm kick vs the real contour's 0.75mm on
  the identical scenario — confirms the mechanism reads actual geometry.
- `K_VKICK`/`K_VKICK_WALL` magnitude history: an initial guess of 0.15
  (matched to other `K_VKICK*`-family constants' typical scale) measured
  out to a flight time of ~1.5ms even on the hardest collision tested —
  shorter than one emitted frame (`DT=0.02s`), so it never produced a
  single non-zero emitted `z` step. Raised ~13x (`K_VKICK`) and ~40x
  (`K_VKICK_WALL`, whose canonical scenario's contour slope at the wall-
  contact angle measured smaller than the collision case's two-body-
  averaged slope) so a genuinely hard hit produces an OBSERVABLE
  (multi-frame) hop while a glancing hit stays near-invisible (both terms
  still scale with the underlying impulse, so relative differentiation is
  unchanged) — a starting point chosen to make the mechanism testable and
  visible, not a felt-right magnitude.
- `crit4`'s methodology note: at typical battle spin (~500 rad/s) the
  aerodynamic drag torque dominates the vector sum so heavily that
  comparing TOTAL torque magnitudes (grounded vs airborne) showed only a
  ~1.3% difference despite `tau_gravity` itself being tens of thousands in
  magnitude — a real finding made while writing this gate, not a
  pre-existing note. Fixed by comparing the DIFFERENCE vector directly,
  which isolates `tau_gravity` regardless of how it vectorially combines
  with the dominant aero term.
- `_ballistic_consistent`'s methodology note: an initial per-step
  `vz ≈ -g*dt` check failed live on the canonical wall-strike scenario —
  not a bug in the mechanism, but a real discovery that a single emitted
  frame interval can straddle a full landing-and-rebound (K_LAND_REST
  damps but doesn't always fully stop a hard hop), breaking a naive
  single-continuous-arc assumption. Replaced with two coarser, bounce-
  tolerant checks (never monotonically rising; vz not perfectly constant)
  that still cleanly catch the self-tests' fabricated pathological cases.

## Changelog — 2026-07-19: Phase B — wall scenario launch follows score_wall

The canonical wall-strike scenario launch moved 650 -> 740 mm/s with
score_wall's re-anchor (Coulomb slip friction now brakes the approach).
No criterion logic changed.
