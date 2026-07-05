# Stadium Physics — Acceptance Criteria

Gate: `sim/score_stadium.py` (exit 0 iff all six criteria pass). Written per
the 2026-07-03 playtest handoff
(`docs/handoffs/2026-07-03-stadium-physics-and-ratchet.md`): the acceptance
instrument is `sim/telemetry.py`, wired into the gate so "the gate passes but
it looks dead" can't recur.

## The failure this exists to prevent

The stadium was not in the physics model. The bowl was a flat plane plus a
wall ring: gravity entered only as a scalar inside friction terms, tops were
pulled inward by a synthetic `K_ORBIT_DAMP * r` velocity term, launch impulse
decayed in under a second, and the capped tip-drive was too weak to sustain
travel. Observed (telemetry on the playtest match): **3.5 revolutions in
86 s, 98% of life under park speed, speed collapsing 145 → 4 mm/s in ~4 s,
pinned motionless at the rim** — "they seem like they're in a vacuum of
space."

## The model (sim/battle.py; simulate.py's Unit-1 gate stays frozen)

The stadium surface is in the equations of motion — the SAME surface
`godot/scripts/Arena.gd` renders (keep them in sync):

- `z'(r) = BOWL_WALL_SLOPE * (r/R_BOWL)^BOWL_PROFILE_EXP` inside `R_BOWL`
  (flat center pocket steepening into a 42° wall, rim depth
  `SLOPE*R_BOWL/(EXP+1)` = 18 mm), then the `WALL_LEDGE_SLOPE` exit ledge out
  to `R_OUT`.
- Gravity is a vector: in-plane pull `a_g = -G * z'/(1+z'^2) * e_r` on a new
  integrated stadium velocity channel `v_grv` (emitted as `vgx/vgy`), with
  rolling-resistance damping `K_GRV_DAMP`. **Orbits emerge**: tangential
  speed (launch + tip drive) is curved by the pull; a body circling where
  `v^2/r = a_g(r)` stays; faster rides higher; spin decay (through the
  rolling ceiling) walks it down the wall into the pocket. No synthetic
  center-pull remains (`K_ORBIT_DAMP` is simulate.py-only now).
- **Tilt emerges**: emitted lean composes the Unit-1 wobble (outward) with
  surface-normal alignment `K_SURF_TILT * atan(z'(r))` (inward) — a top
  riding the wall visibly banks, and the larger contact lever correctly
  costs spin through the Coulomb drain.
- Tip drive force is Coulomb-bounded: accel `= K_TIP_DRIVE * mu_tip * G *
  a_tip/(a_tip + TIP_SAT_MM)` — saturating in tip size (never `a_tip^2`),
  throttled to zero as TOTAL velocity along the roll direction reaches the
  rolling ceiling `|spin|*a_tip` (a non-slipping tip pushes nothing; without
  this, gravity-carried speed lets the drive pump a top over the rim).
- The wall-strike model (score_wall.py's gate) is unchanged; the strike's
  radial kill now also covers the stadium channel. The dish's rim slope drop
  onto the ledge is the ring-out exit ramp — genuinely over-speed tops can
  escape over it, which is the physical ring-out mechanism.

## Criteria (all read from emitted trajectories via sim/telemetry.py)

Solo runs use the default-match-style "rip" launch (mostly tangential,
~445 mm/s, 3000 rpm) for both Tier-0 references; the match run uses the
default 1v1 launch log.

1. **Circles, not parked** — ≥ 20 revolutions about center, parked fraction
   ≤ 0.30, no permanent settle before 80% of life — for BOTH references.
   *Self-tests:* the pinned-at-rim playtest shape must FAIL; a flat-stadium
   run (`BOWL_WALL_SLOPE=0`) must FAIL (the dish is load-bearing).
2. **Gradual speed decay** — mid-life mean speed ≥ 15% of peak and
   ≥ 40 mm/s (the old model collapsed to ~4 mm/s by t=4 s). Shares the
   pinned self-test.
3. **Slope tilt** — mean emitted lean over the outer half of visited radii
   exceeds the inner half by ≥ 0.04 rad. *Self-test:* `K_SURF_TILT=0` must
   FAIL (lean must come from the surface, not wobble bookkeeping).
4. **Spiral-in** — mean radius over the first quarter of life exceeds the
   last quarter by ≥ 10 mm (pinned-at-wall and parked-at-center both fail).
5. **Energy honesty** — total mechanical energy (spin KE + translational KE
   + `m*G*z(r)` on the dish) from emitted steps never rises > 0.5% in a step
   and ends below its start, outside the wall zone — gravity exchanges,
   drive is paid from spin, friction drains; nothing is a power source.
   *Self-test:* a fabricated speed-and-radius-gaining spiral must FAIL.
6. **Match telemetry** — the default 1v1: longest-lived body ≥ 30
   revolutions with parked fraction ≤ 0.30, every body's path ≥ 2.5 m, and
   no body telemetry-classified PARKED.

## Landed numbers (2026-07-03, K_TIP_DRIVE=0.12, K_GRV_DAMP=0.08,
BOWL_WALL_SLOPE=0.9, BOWL_PROFILE_EXP=3, K_SURF_TILT=0.85)

- PagodaCalm rip: 53 revs, 0% parked, mid speed 180 of 447 peak, spiral
  55 → 39 mm, life ~60 s (topple).
- THE FIST rip: 72 revs, 0% parked, mid speed 211 of 446 peak, life ~88 s.
- Default match: FIST wins by surviving (87 s, 72 revs, spiral 64 → pocket);
  PagodaCalm rides the outer slope at 550+ mm/s and is battered out at ~9 s
  after a 33-collision exchange — vs the old model's two tops parked at the
  rim for 86 s.
- All prior gates re-run green: score.py, score_collision (5/5, BETA_DEPEN
  0.4→0.7 for the harder downhill approaches), score_match (5/5),
  score_stats (4/4), score_drive (6/6 incl. umbrella), score_wall (5/5 with
  physics-rescaled scenario speeds — see that doc's changelog).

## Changelog — 2026-07-05: tilt-dependent grip + radial bite ("tooth")

See `docs/drive-acceptance-criteria.md`'s matching changelog entry for the
full description (tilt-dependent normal force + new `K_TIP_BITE` radial
climb term, both in `sim/battle.py`, gated by grip and `K_SURF_TILT`).
Re-landed here at K_TIP_BITE=0.10, PagodaCalm(+THE FIST): 50/71 revs,
0% parked, mid speed 230/449 (A) and 223/446 (B) peak, lean inner/outer
0.142/0.200 rad (split r=50mm), spiral 58→41mm, worst energy-honesty step
+7.25e-4 (A) / +0.0 (B) — all 6 criteria and both self-tests (flat-dish,
no-tilt) pass unchanged.

One self-test fix was needed: an early `K_TIP_BITE` value leaked a spurious
lean/radius correlation into crit3's no-tilt self-test (an ungated radial
push correlating with wobble state, not real surface tilt) — fixed by
gating both grip and bite through the same `K_SURF_TILT` coupling, not just
through the grip magnitude. See battle.py's `contact_tilt_factor()` comment.
