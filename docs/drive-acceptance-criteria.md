# Bit-Tip Drive — Acceptance Criteria

Gate: `sim/score_drive.py` (exit 0 iff all seven criteria pass). Like the unit
gates, these thresholds are a starting proposal tuned against the two Tier-0
references, not settled physics — but the *shape* of each criterion is the
contract.

## The failure this exists to prevent

Before the drive landed, a top translated for ~5 seconds after launch (decaying
impulse velocity), then sat still spinning in place with falling RPM. Nothing
converted spin into travel. In reality the bit's tip shape determines how spin
and friction turn into motion around the stadium: a flat tip rides its rim and
wanders aggressively, a needle stays planted, rubber grips hard and trades
lifetime for speed.

## The model (sim/battle.py; simulate.py deliberately frozen)

A leaned top contacts the bowl at a point offset `a_tip` from its spin axis:

```
a_tip   = min(tip_r_flat, tip_r_curv * sin(lean + LEAN_0_RAD))   [mm]
tau_tip = mu_tip * m * g * a_tip                # Coulomb tip torque
drain   : dspin/dt -= sign(spin) * K_TIP_TORQUE * tau_tip / I_spin   (unthrottled)
drive   : a_cmd = K_TIP_DRIVE * (tau_tip / I_spin) * a_tip, along
          sign(spin)*(sin psi, -cos psi) + small outward bias (psi = lean_az),
          slip-faded and hard-capped at the rolling ceiling |v_drv| <= |spin|*a_tip
```

The drive lives in its own velocity channel (`vx_drv/vy_drv`, emitted per step
as `vdx/vdy`) so the ceiling never eats collision knockback. The drain is the
energy source: translation is always paid for out of spin (<10% of the drain at
the ceiling), which also moves most of battle.py's spin decay from the authored
quadratic onto the physical Coulomb term (`K_DRAG_RESID` keeps the remainder).
`tip_r_flat_mm` / `tip_r_curv_mm` / `mu_tip` are measured from the bit mesh by
`sim/analyze.py` (`tip_metrics`), never authored; combos without a measurable
bit get documented defaults (defaults-not-zero, so an unknown bit still moves).
`simulate.py` keeps the original single-K_DRAG law: the Godot pipeline runs
battle.py for everything, and the Unit-1 gate stays byte-identical.

## Criteria

1. **Sustained travel** — Reference A solo (3000 rpm, quiet launch): every 10s
   window of [5s, 0.9·death] has mean |v| ≥ 5 mm/s, some window reaches
   ≥ 20 mm/s, and no 3s stretch sits within a 5mm RMS radius while spin is
   healthy. *Dynamic self-test:* the same metric must FAIL with
   `K_TIP_DRIVE=0` (proves it catches the original translate-then-park bug).
2. **Tip-response ordering** — identical body, three tips (point/flat/rubber):
   mid-life mean speed strictly increases (≥10% per step) and lifetime strictly
   decreases (rubber ≤ 0.75× point) — the calibration corpus'
   mobility-vs-stamina tradeoff, from tip fields alone. *Self-test:* swapping
   point and rubber tip fields must swap the measured ordering.
3. **Energy ledger** — from emitted steps only, outside wall contact: total
   ½I·spin² + ½m|v_drv|² never rises, and each step's drive-KE gain fits the
   drain budget alpha·a_tip·I·|spin|·dt. *Self-test:* a fabricated trajectory
   with rising drive KE at constant spin must FAIL.
4. **Rolling ceiling** — |v_drv| ≤ 1.05·|spin|·a_tip at every emitted step,
   with a_tip rebuilt by the scorer from emitted lean + body tip metadata.
   *Self-test:* a fabricated 2×-ceiling step must FAIL.
5. **Spin cost** — driven |spin(t)| never exceeds the residual-drag-only
   baseline (the drain is really there), and battle-side t_half stays in
   (10, 90)s for BOTH reference fixtures.
6. **Umbrella no-regression** — `score.py` (on the frozen Unit-1 fixture),
   `score_collision.py`, `score_match.py`, `score_stats.py` all still exit 0.
   (`score_collision.py` criterion 2's decay baseline was repaired to
   integrate the combined quadratic+Coulomb law numerically — the one landed
   scorer this change touches.)
7. **Point anchoring** — a true point/needle tip's solo-run drive-channel
   mid-life speed must be ≤ 1.5% of a flat tip's, on the SAME body (a
   MAGNITUDE bound, distinct from criterion 2's ordering-only check — an
   ordering alone doesn't rule out "barely less driven than flat"). *Dynamic
   self-test:* reverting BOTH `TIP_SAT_MM_BY_TYPE` (cleared) AND
   `TIP_SAT_EXP` (back to 1.0) together must FAIL.

## Landed numbers (2026-07-03, K_TIP_TORQUE=0.6, K_DRAG_RESID=1.5e-5,
K_TIP_DRIVE=4.0, K_TIP_DAMP=1.0, TIP_DRIVE_BIAS_RAD=0.25)

- Reference A (flat 4.34mm tip): min/max 10s-window speed 7.4/46.0 mm/s,
  t_half 47.8s, topple death at 63.8s. Reference B (defaults): t_half 50.2s.
- Tip triplet on the Reference A body: point 1.7 mm/s / 287s life;
  flat 41.4 mm/s / 50s; rubber 125.1 mm/s / 24s.
- Collision gate crit-4 contour margin with the drive on: 53% (was 17%).

## Changelog — 2026-07-03 (later): stadium-physics revision of the force law

With the stadium in the physics model (`docs/stadium-acceptance-criteria.md`)
the drive's job changed from "only source of sustained travel on a flat
plane" to "sustains the gravity-curved orbit against rolling losses", and
two force-law problems surfaced. Criteria semantics are untouched; the gate
still passes 6/6.

- **Coulomb-bounded, saturating force:** `a_cmd = K_TIP_DRIVE * mu_tip * G *
  a_tip/(a_tip + TIP_SAT_MM)` (dimensionless K_TIP_DRIVE=0.12, TIP_SAT_MM=2).
  The old `a_cmd ∝ a_tip^2 * m/I` gave a 4.3mm flat tip ~430 mm/s^2 of
  sustained push — enough to catapult any top over the rim from a quiet
  launch. Friction acceleration cannot exceed the cone and does not scale
  with the square of contact size; m/I stays in the drain, where inertia
  belongs.
- **Throttle on TOTAL velocity:** the slip-fade now measures the whole
  body's velocity along the roll direction, not the drive channel's own —
  a tip that is already rolling (carried by gravity/knockback) pushes
  nothing. Without this the drive re-aims its stored channel around the
  orbit for free and pumps energy without bound.
- Drive direction now derives from the outward radial azimuth directly
  (emitted `lean_az` composes wobble with the new inward slope tilt, so it
  no longer always points outward). `K_TIP_DAMP` 1.0 -> 0.3,
  `TIP_DRIVE_BIAS_RAD` 0.25 -> 0.05: the dish now does the shaping the
  flat-plane wander needed.
- Re-landed numbers: sustained windows min 106 / max 177 mm/s; tip ordering
  point/flat/rubber = 30/274/410 mm/s, lifetimes 289/50/24 s; t_half A=58.5s
  B=50.3s; ceiling worst ratio 0.109; umbrella green.

## Changelog — 2026-07-05: tilt-dependent grip + radial bite ("tooth")

The tip-torque and drive terms above assumed a constant normal force (m*g)
and a purely tangential drive force — a tip's spin could only push a top
sideways, never let it dig in and climb the dish wall (the "slippery bit"
problem). Two additions in `sim/battle.py`, both gated by the SAME
`contact_tilt_factor()` grip term (1.0 when lean tracks the real dish
surface normal, falling toward 0 as lean diverges from it — a top fighting
the slope skates, one riding it digs in):

- Tip torque (`alpha_tip`) and drive accel (`a_cmd`) are now scaled by grip
  instead of using a bare `m*g`/`G`.
- A new radial force (`a_bite`, gain `K_TIP_BITE`, per-body `tip_bite`
  coefficient) pushes along the outward/up-slope direction — the missing
  "tooth" that lets a well-gripping tip under spin add real climb, not just
  tangential drift. It carries its own spin drain (`alpha_bite`, mirroring
  `alpha_tip`'s formula) so the stadium stays an energy sink, not a source.
  Both grip and bite are additionally gated by `K_SURF_TILT` directly (not
  just through the grip factor) — without that same real-surface-alignment
  coupling there's no meaningful "up-slope" direction for bite to act along,
  and an ungated bite term was found to leak a spurious lean/radius
  correlation into `score_stadium.py`'s crit3 no-tilt self-test.
- `score_drive.py`'s drive-off self-test now zeroes both `K_TIP_DRIVE` and
  `K_TIP_BITE` (two independent contact-force terms now drive sustained
  travel, so a true sit-still baseline needs both off).
- `K_TIP_BITE` landed at **0.10** (down from an initial 0.15): above that,
  bite's per-step energy delivery outpaces `alpha_bite`'s drain payment
  enough to trip `score_stadium.py` crit5's 0.5%/step energy-honesty
  tolerance. No other threshold in this doc needed re-derivation — all 6
  criteria and both self-tests pass unchanged at these landed numbers.
- Confirmed via `sim/telemetry.py`: a `tip_bite=1.0` top rides dramatically
  higher on the dish than a `tip_bite=0.0` top on the same body (mean radius
  63mm vs 47mm, max radius 110mm vs 66mm, time spent past 60mm radius 65%
  vs 8%) — the climb effect is real and differentiates tip designs, not
  just a tuning artifact.

## Changelog — 2026-07-11/12: rigid-body port, and a deliberate scope decision

**2026-07-11 (Phase 1a):** the drive channel's inputs (`lean` for `a_tip`,
`spin` for direction) are unaffected code-wise — they already read `Body`'s
scalar mirrors, which are now genuinely real (rigid-body-derived) values
rather than heuristic ones, so the drive model started consuming real
physics with no code change of its own. Two things DID need recalibration
because the values flowing through them changed: `crit2_tip_ordering`'s
speed metric (total velocity `vx/vy` -> drive-channel-only `vdx/vdy`, since
total velocity also carries dish-orbit motion that swamped the
drive-channel signal under the new, much larger real lean angles — see
`sim/score_drive.py`'s docstring for the full reasoning) and `crit5`'s
`t_half` band (10-90s -> 1-20s, same root cause as `score_solo.py`'s
recalibration: `K_DRAG_RESID`'s real aerodynamic drag now dominates decay).
All 6 criteria pass with these changes; nothing about the drive model
itself moved.

**2026-07-12 (Phase 1c) — tip-drive's translational force generation
deliberately NOT unified with `_rotational_torque`'s real Coulomb contact
friction.** The plan for this phase called for tip-drive to become
"contact-point forces" like collision/wall-strike did. On inspection, two
things were true that changed the actual scope needed:

1. The drive channel's GEOMETRY inputs were already correct (see above) —
   there was no stale-heuristic gap to close there.
2. The drive channel's FORCE MAGNITUDE remains a separate, hand-authored
   Coulomb-bounded formula (`a_cmd` above), not literally derived from
   `_rotational_torque`'s own friction force at the same contact point.
   Unifying them is a real architectural improvement, but a high-risk,
   high-recalibration-cost one: this is the single most delicately-tuned
   mechanism in the sim (see "the failure this exists to prevent" above —
   a previously-shipped, hard-won fix for a genuine bug), and there is no
   live correctness gap it would close. `score_solo.py`'s `crit10_energy_
   honesty` (added 2026-07-11) already verifies, using the real I1/I2/I3
   tensor via the shared `telemetry.mech_energy` helper, that TOTAL system
   energy (rotational + translational + gravitational PE, across a full
   solo run that exercises the drive channel throughout) never manufactures
   itself — so the two-independent-friction-mechanisms setup is not
   silently creating free energy in practice, just not architecturally
   unified. `crit3_energy_ledger`'s narrower scalar-KE formula (`0.5*I*
   spin**2` + drive-channel KE) was double-checked against this same
   concern and found to be correctly scoped as-is: it deliberately isolates
   the drive channel's OWN local energy budget (spin KE it actually reads
   from, plus the KE it produces), not overall system energy — using the
   full tensor there would mix in transverse wobble KE that has nothing to
   do with the drive budget being tested, and risk false failures from
   ordinary nutation. Deferred, not dropped: a future pass could derive the
   drive force from the real friction force directly, at the cost of
   re-deriving/re-tuning most of this doc's landed numbers from scratch.

## Changelog — 2026-07-13: tip-type threading + saturation steepening
(Phase 1 of the tip-contact-realism/vertical-DOF/quake-bit initiative)

Playtest feedback on the landed rigid-body port: "a needle tip bit produces
linear-ish motion when it should really hold a top in place. Same with ball -
they all kind of perform the same." Root cause: `analyze.py` already computed
a `tip_type` classification (point/flat/ball/rubber) but it was discarded
before reaching `battle.py` — only the numeric `mu_tip` survived, and
point/ball shared the same `mu_tip` (0.11), so nothing distinguished them
beyond raw `tip_r_flat`/`tip_r_curv`. This does NOT reopen the 2026-07-12
decision to keep the drive channel's force magnitude un-unified with
`_rotational_torque`'s contact friction — it works around that boundary.

- `Body` now carries `self.tip_type` (from `props["bit_tip"]`, threaded all
  the way from `analyze.py`, which also now exports the previously-discarded
  `tip_sharpness`).
- Saturation curve gained an exponent: `sat = (a_tip/(a_tip+sat_mm)) **
  TIP_SAT_EXP` (new `params.py` constant, default 1.6, tunable in
  `sim/tuning.py`'s "Tip Drive & Movement" group).
- New `TIP_SAT_MM_BY_TYPE = {"point": 6.0, "ball": 1.0}` in `battle.py` (a
  code-level dict, not a tuning-surface scalar — `score_tuning.py`'s param
  filter is `(int, float, str)`-only) overrides the global `TIP_SAT_MM` per
  tip type when present. A **larger** `SAT_MM` suppresses drive more (harder
  to saturate) — verified numerically before landing after an initial wrong-
  direction draft (`{"point": 0.6, ...}`, which would have made point *more*
  driven, not less).
- **Key finding, discovered while designing criterion 7's self-test:**
  `TIP_SAT_EXP` and `TIP_SAT_MM_BY_TYPE` are *synergistic*, not independently
  load-bearing. Either alone barely moves point's drive speed off its
  ~0.028 baseline ratio to flat (EXP=1.6 alone: ~0.029; per-type alone:
  ~0.028 — both indistinguishable from doing nothing); only combined do they
  reach ~0.009. This traces to the hard rolling-ceiling clamp
  (`|v_drv| <= |spin|*a_tip`, unrelated to either lever): with the default
  exponent (1.0), point's `a_cmd` was already large enough to reach that
  geometry-bound ceiling well within a typical run regardless of `sat_mm`, so
  the ceiling — not the saturation curve — was setting the achieved speed;
  only the steeper exponent (1.6) slows the approach enough for `sat_mm`'s
  value to actually matter. Criterion 7's self-test disables both levers
  together for this reason, not just the per-type dict — testing either in
  isolation doesn't reproduce the mechanism.
- New `crit7_point_anchoring` in `score_drive.py`. First draft used
  `tol_ratio=0.15` and only disabled `TIP_SAT_MM_BY_TYPE` in its self-test;
  both were wrong — 0.15 was so loose that point's raw, pre-Phase-1 geometry
  (0.4mm flat / 1.0mm curv vs flat's 2.0mm/50mm) already cleared it with the
  *entire* new mechanism disabled, making the self-test untestable in
  principle. Landed at `tol_ratio=0.015`, self-test reverting both levers.
- Landed numbers: point/flat drive-channel mid-life speed 0.33/37.47 mm/s
  (ratio 0.009, need ≤0.015); reverting both new levers to their pre-Phase-1
  defaults gives ratio ~0.028 (correctly fails). All 7 criteria pass;
  `score_solo.py` crit10 (system-wide energy honesty) spot-checked and stays
  green (worst step +0.00e+00).
