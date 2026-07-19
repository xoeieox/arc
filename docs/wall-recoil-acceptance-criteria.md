# Stadium Wall Recoil — Acceptance Criteria

Gate: `sim/score_wall.py` (exit 0 iff all six criteria pass). Thresholds are
a starting proposal (mirroring the handoff sketch in
`docs/handoff-render-assembly-and-stadium-contact.md` §3), not settled physics.
Criterion 6 (added 2026-07-12, rigid-body port Phase 1c) verifies the
transverse-torque mechanism described in that phase's changelog below.

## The failure this exists to prevent

The bowl wall was a purely conservative restoring spring: a body pushed past
`R_BOWL` was shoved back toward center with **no** energy loss and **no**
tangential effect, so a body riding the rim kept all its speed and spin and
slid frictionlessly along the wall.

## The model (sim/battle.py step 4; battle.py only — simulate.py's polar
model is radius-clamped and never expresses wall contact)

A body **crossing into** the wall zone (`R_BOWL < r <= R_OUT`) with outward
radial speed `v_r` in `[WALL_STRIKE_MIN_MM_S, WALL_CLIMB_MM_S]` takes a
discrete strike:

- **Recoil:** the combined radial velocity (impulse + drive channels) reflects
  to `-WALL_RESTITUTION * v_r` (e < 1: inelastic, kinetic energy lost). The
  drive channel's radial part dies against the wall; the reflection rides the
  impulse channel.
- **Spin scrub:** the blade contour catches the wall — angular impulse
  `WALL_SPIN_SCRUB * J_wall * r_blade` with `J_wall = m*(1+e)*v_r`, capped at
  `WALL_SCRUB_CAP` of current spin per strike, never flipping the spin sign.
  A wall-battered top loses its legs: the scrub lowers the drive's rolling
  ceiling `|spin| * a_tip` through the shared spin state.
- Contact slower than `WALL_STRIKE_MIN` rests on the original soft spring (a
  top rolling along the ridge). Hits above `WALL_CLIMB` skip the reflection
  and climb the rim under spring deceleration, so knockback can still cross
  `R_OUT` — ring-out (Unit 3) semantics are untouched.
- Strikes are recorded in a new additive `wall_strikes` trajectory list
  (schema-optional; used by the gate to anchor strike times — the physics is
  verified from emitted steps, never trusted from the events).

## Criteria

1. **Energy loss on strike** — translational KE (from emitted `vx/vy`, which
   sum all velocity channels) strictly drops across the first strike, and
   |spin| does not rise. *Self-test:* a fabricated reflection that leaves
   faster than it arrived must FAIL.
2. **Recoil direction** — first emitted step after the strike moves inward
   (radial velocity < 0) and the body re-enters the bowl within 0.5s — no
   pinned frictionless slide. *Self-test:* a fabricated trajectory parked
   outside `R_BOWL` pushing outward must FAIL.
3. **Restitution bound** — outgoing radial speed <= incoming radial speed
   (e <= 1; no teleport / energy injection). Shares the criterion-1 self-test.
4. **Ring-out reachable** — a hard approach (900 mm/s launch) still crosses
   `R_OUT` and dies `ring_out`.
5. **No-op inside bowl** — a near-center body (needle tip, quiet launch, 30s)
   produces byte-identical trajectories under different `WALL_RESTITUTION`
   values and records zero strikes.
6. **Transverse torque** (added 2026-07-12) — a wall strike measurably knocks
   the top's spin axis off-kilter, not just its radial velocity/Z-spin; see
   the changelog below for the full derivation and why the test scales
   `com_height_ratio` rather than comparing mechanism-on/off directly at
   baseline (the default scenario's own pre-strike lean drift swamps a
   direct comparison at that scale).

## Landed numbers (2026-07-03, WALL_RESTITUTION=0.45, STRIKE_MIN=20,
CLIMB=300, SPIN_SCRUB=0.2, SCRUB_CAP=0.05)

- Moderate strike (200 mm/s launch): v_r 79.2 -> 38.8 mm/s inward,
  translational KE 139935 -> 33709 (76% lost), spin 312.3 -> 310.8 rad/s.
- Hard approach: ring_out at t=0.28s. No-op run: identical steps, max_r 10mm.
- Drive gate + all four unit gates re-run green after the change
  (`sim/score_drive.py` RESULT: PASS including umbrella).

## Changelog — 2026-07-03 (later): stadium-physics rescale

With the stadium in the physics model (`docs/stadium-acceptance-criteria.md`)
reaching the rim from center costs real climb energy (`G*z(R_BOWL)`, rim
depth 18mm), so the gate's scenario launch speeds were rescaled — criteria
semantics untouched: moderate strike 200 -> 600 mm/s (arrives in the same
20-300 strike window), hard ring-out 500 -> 900 mm/s. K_WALL 100 -> 30 (the
ledge's real gravity now does most of the containment). Re-landed numbers:
strike v_r 234 -> 118 mm/s inward, KE 1225881 -> 309626 (75% lost), spin
313.3 -> 309.0; hard approach ring_out at t=0.14s; no-op unchanged.

## Changelog — 2026-07-06: stadium resize rescale

`docs/stadium-acceptance-criteria.md`'s resize (`R_BOWL_MM` 80->160,
`BOWL_WALL_SLOPE` 0.9->0.5, no more sloped ledge) roughly doubles the
distance/time from center to the rim, so `K_GRV_DAMP`'s rolling-resistance
decay eats far more of a radial launch's speed before it arrives. The
strike window (still 20-300 mm/s arrival speed, unchanged) now sits at a
narrow, different launch-speed band rather than the old wide-open range —
below it the launch never crests the longer climb, above it arrival speed
already exceeds `WALL_CLIMB_MM_S`. Moderate strike rescaled 600 -> 610 mm/s
(binary-searched: a clean strike band was found at 610-670 and 700-760
mm/s); hard ring-out stays 900 mm/s (still cleanly rings out). Re-landed
numbers: strike v_r 116 -> 54 mm/s inward, KE 350640 -> 115823 (67% lost),
spin 308.6 -> 306.8; hard approach ring_out at t=0.24s; no-op unchanged
(max_r=24.9mm, strikes=0). All 5 criteria pass.

## Changelog — 2026-07-11/12: rigid-body port (strike-speed recalibration,
## then Phase 1c contact-point torque)

**2026-07-11 (Phase 1a):** real lean/precession dynamics (replacing the old
wobble heuristic) feed `contact_tilt_factor`'s grip and `a_tip_of`'s contact
lever, shifting how fast a top climbs the dish enough to narrow the strike
window to ~620-680 mm/s (was 610-670/700-760). Moderate-strike launch speed
rescaled 610 -> 650 mm/s (centered in the new band); no criteria semantics
changed. All 5 criteria pass (`sim/score_wall.py`).

**2026-07-12 (Phase 1c):** the wall recoil impulse (magnitude `J_wall`,
already computed for the existing radial reflection + budgeted spin-scrub)
now ALSO produces a transverse (off-axis) angular impulse, applied at a 3D
lever arm from COM to the wall-contact point — exactly the same mechanism
`docs/unit-2-acceptance-criteria.md`'s Phase 1b changelog added for
top-vs-top collisions (see that doc for the full derivation and the
`K_COLLISION_LEVER_FRAC` dial, reused here unchanged — one "how far above
COM does a side impact land" convention for both hit types). This is what
lets a hard rim strike ALSO knock a top's spin axis off-kilter, not just
scrub spin and bounce it back. Only transverse (X,Y body-frame) components
are applied; the Z-axis stays with the existing budgeted spin-scrub, same
double-counting rationale as the collision port. All 5 (pre-existing)
criteria still pass unchanged (energy-loss KE shifted by <0.03%, a
second-order feedback effect of lean now influencing subsequent-substep
contact geometry — not a regression).

A 6th criterion (`crit6_transverse_torque`) was added the same session,
after a Phase 1c review flagged that — despite being documented as "the
SAME pattern" as collision — the wall port had no equivalent gate,
only manual verification. Directly comparing mechanism-on vs off at the
default (1x COM) scenario is too noisy to gate on: the moderate-strike
launch travels for ~1s before reaching the wall, and by then background
lean drift from ordinary solo dynamics (unrelated to this mechanism) is
the same order of magnitude as the strike's own marginal contribution
(measured on/off deltas: 1.38deg vs 1.40deg — no clean signal). Scaling
`com_height_ratio` 1x/1.5x/2x on the identical launch (same controlled
method as `score_collision.py`'s `crit6_com_height_liability`) isolates it
cleanly regardless of that background — measured delta grows
0.50->0.82->1.35deg — and re-running the 2x case with
`K_COLLISION_LEVER_FRAC=0` collapses the delta to ~0.00deg, proving
attribution. All 6 criteria pass.

## Changelog — 2026-07-19: Phase B — canonical strike launch 650 -> 740 mm/s

The unified contact model's Coulomb slip friction brakes the approach
(Contensou-lubricated, but real), so 650mm/s no longer reaches the rim
inside the strike window; measured window at 3000rpm is ~740-770 (149-218
mm/s arrival), with faster launches legitimately climbing out (ring-out
preserved, crit4 unchanged). No criterion logic changed.
