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

**Phase B (2026-07-19): the unified tip-contact model** — the heuristic drive
channel (`K_TIP_DRIVE` saturation curves, per-tip-type `TIP_SAT_*` constants,
outward bias, bite, hard rolling-ceiling clamp) is retired. Translation and
rotation now share ONE law (`battle._contact_torque_force`, a parity-gated
scalar port of `sim/tipcontact.py` — see `docs/tipcontact-acceptance-
criteria.md`):

```
contact  : exact facet+cap lowest-point solve (rim offset r_flat below the
           facet half-angle; r_curv*sin(lean) on the zone above it)
slip     : v_com(total) + omega x r_contact, horizontally projected
F        : -mu*N * slip / sqrt(|slip|^2 + (a_eff*w_z)^2 + LAMBDA^2)
           applied to the COM (the vx_drv grounded channel) AND as torque
drilling : -(2/3)*mu*N*a_eff, Contensou-starved by translation slip
```

`N = m*g*grip` (dish-alignment grip factor unchanged; airborne suspends
contact). The dish's in-plane gravity feeds the SAME grounded channel — the
old split measurably produced an opposing-channels standoff that parked every
top. Travel direction, magnitude, and the rolling ceiling all EMERGE from
slip geometry; the Contensou patch coupling ("a spinning patch is
lubricated") is what lets flat tips carry launch momentum. `tip_r_flat_mm` /
`tip_r_curv_mm` / `mu_tip` are measured from the bit mesh by `sim/analyze.py`
(`tip_metrics`), never authored; `A_PATCH_MAX_MM` caps the spinning-patch
terms at the elastic load-bearing patch. `simulate.py` keeps the original
single-K_DRAG law: the Godot pipeline runs battle.py for everything, and the
Unit-1 gate stays byte-identical.

## Criteria

Canonical scenario: rim-side spawn with a tangential push (x=-60, vy=300
mm/s, 3000 rpm) — a real launcher always imparts translation; a top placed
dead-still at the pocket legitimately settles, in the sim as in reality.

1. **Sustained travel** — Reference A solo: every 10s window of
   [5s, 0.9*death] has mean |v| >= 5 mm/s, some window reaches >= 12 mm/s,
   and no 3s stretch sits within a 5mm RMS radius while spin is healthy.
   *Dynamic self-test:* the same metric must FAIL a genuinely parked run (a
   quiet drop at the box stadium's dead center — the model's real parked
   state).
2. **Tip-response ordering** — identical body/launch, three tips
   (point/flat/rubber, sharp-edged fixtures: r_curv = r_flat for flat and
   rubber — huge r_curv fixtures are literal tippe-tops under the exact
   contact solve): mid-life mean total speed must give flat AND rubber each
   >= 2x point, and lifetime strictly decreases point > flat > rubber with
   rubber <= 0.85x point. Higher mu buys drive only up to Contensou
   saturation (measured flat-vs-rubber speed gap is a few %), so the surplus
   mostly costs life — the mobility-vs-stamina tradeoff, from tip geometry
   alone. *Self-test:* swapping point and rubber tip fields must swap the
   measured ordering.
3. **Coulomb acceleration bound** — from emitted steps only (wall-zone,
   airborne, and quake-event steps excluded): the grounded channel's speed
   never grows faster than 1.10x the Coulomb cone + dish pull,
   d|v_drv|/dt <= 1.10*(mu*G + G*dish_slope-pull). Replaces the old
   alpha_tip_coeff drain-budget ledger (K_TIP_TORQUE proxy retired).
   *Self-test:* a fabricated 3000 mm/s^2 channel acceleration must FAIL.
4. **Friction braking** — box stadium (no dish forces), flat fixture,
   1000 rpm, launched at 420 mm/s: |v| falls below 0.25x launch within 1.0s,
   stays below through 3.0s, and deceleration never exceeds the Coulomb cone
   + impulse-decay bound. The physical replacement for the old hard
   rolling-ceiling clamp (friction brakes super-rolling translation instead
   of a scripted cap). *Dynamic self-test:* `battle.K_TIP_COUPLE = 0` (the
   pre-Phase-B torque-only split) must FAIL — only K_IMP_DAMP then acts and
   the speed at 1s is ~90% of launch.
5. **Spin cost** — driven |spin(t)| never exceeds the residual-drag-only
   (aero) baseline, and battle-side t_half stays in (1, 20)s for BOTH
   reference fixtures (unchanged from the rigid-body-port re-band; the
   unified drain only ADDS to aero, so the envelope claim is unchanged).
6. **Umbrella no-regression** — `score.py` (frozen Unit-1 fixture),
   `score_collision.py`, `score_match.py`, `score_stats.py` all still exit 0.
7. **Point anchoring** — a true point/needle tip on the SAME body and launch:
   mid-life speed <= 0.35x the flat tip's AND lifetime >= 2.0x the flat's.
   The old 0.015 speed ratio was manufactured by the retired TIP_SAT
   suppressors on an isolated drive channel; the new bound is pure geometry
   (measured 0.28 / 2.17x) and the paired life bound keeps "anchors" strong:
   holds its ground AND outlasts. *Dynamic self-test:* giving the point
   fixture the flat's tip geometry (label and mu unchanged) must FAIL —
   anchoring is geometry-driven, not label-driven.

## Landed numbers (2026-07-19, Phase B: unified contact model,
K_DRAG_RESID=6e-4, A_PATCH_MAX_MM=1.0, K_IMP_DAMP=0.1)

- Reference A (flat 4.34mm tip): min/max 10s-window speed 12.4/15.1 mm/s,
  t_half 3.2s, topple death at 33.5s (rides its rim at lean ~0.35 — the
  mobile, fragile attack archetype). Reference B (defaults): t_half 6.7s,
  sleep-out at 95.3s wandering at ~19 mm/s (the stamina archetype).
- Tip triplet on the Reference A body: point 5.7 mm/s / 110s life;
  flat 20.3 mm/s / 51s; rubber 21.0 mm/s / 39s.
- Braking scenario: 420 mm/s falls to 18.5 mm/s at 1.0s (bound 105).

## Changelog — 2026-07-19: Phase B — the unified tip-contact model replaces the drive channel

The whole gate was rewritten for the Phase B swap (see
`docs/tipcontact-acceptance-criteria.md` and CLAUDE.md for the engine side):
the drive channel this gate originally scored no longer exists. Every
criterion kept its INTENT (no parking, tip differentiation, energy honesty,
no super-physical translation, spin pays, needle anchors) but was re-anchored
to the unified model:

- Canonical scenario gained a tangential launch component. Measured basis: a
  quiet near-center launch legitimately settles under the honest model (and
  under reality), and the dish sloshes even a friction-severed body around
  for free — so "sustained travel from nothing" was testing launcher physics,
  not tip physics.
- crit1 v_peak 20 -> 12 mm/s (the pumped drive-channel speeds are gone;
  measured healthy wander 12-15 mm/s). Its self-test became a real
  parked-run check: severing the force coupling can no longer produce
  parking (the dish moves the body), so the coupling discrimination moved
  into crit4 where it belongs.
- crit2's speed metric moved from the vdx/vdy channel back to total
  velocity (the grounded channel now carries dish-orbit motion too — no
  emitted channel isolates "tip drive", and total travel IS the claim), the
  >=10% strict speed ladder became "flat and rubber each >= 2x point"
  (measured flat/rubber gap ~3% — mu saturates under Contensou coupling),
  and the fixtures' r_curv values were fixed (50/40mm put the curvature
  center above the COM: literal tippe-tops under the exact solve).
- crit3 (energy ledger) became the Coulomb acceleration bound: the
  alpha_tip_coeff budget formula died with K_TIP_TORQUE; the honest
  emitted-trajectory bound is the friction cone + dish pull.
- crit4 (rolling ceiling) became the braking scenario: the ceiling is no
  longer a clamp to verify — it emerges (slip self-limits) — so the gateable
  claim is that friction genuinely brakes super-rolling translation, with
  the severed-coupling model as the dynamic counterexample.
- crit7 0.015 -> 0.35 speed ratio + a new >= 2x life bound (the old number
  measured the authored suppressors, not physics; measured geometric ratio
  0.28/2.17x). Self-test became a geometry swap (the old one monkey-patched
  constants that no longer exist).
- score_quake.py crit5 (which called crit4 directly) now calls the Coulomb
  bound; quake_event steps are excluded inside the criterion.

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
