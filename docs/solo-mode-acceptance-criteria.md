# Solo Sim Mode — Acceptance Criteria

Gate: `sim/score_solo.py` (exit 0 iff all ten criteria pass). Mirrors
`docs/wall-recoil-acceptance-criteria.md`'s format and rigor for a smaller,
non-Unit feature. Criteria 6-10 (added 2026-07-11, Phase 1a of the
rigid-body physics port — see `docs/rigidbody-acceptance-criteria.md`)
re-express the old heuristic-model behavior contracts (`sim/score.py`'s 5
Unit-1 criteria) against `battle.py`'s real Euler-equations engine.

## What this is

Launch one top alone and watch it play out — spin, drift, wall recoil,
topple — with no opponent and no win condition. Explicitly named as in-scope
in `docs/playable-state-scope.md`'s open-ended "Beyond Unit 4" tier ("a dumb
non-learning AI opponent for solo play" — this mode is simpler still, since
there's no opponent at all). Pairs with the physics tuning panel as a
lightweight way to see what a tuning change actually did without running a
full 1v1 match.

## The model

`sim/arc_pipeline.py`'s new `"solo"` mode is structurally close to the
existing `"preview"` mode (both call `battle.simulate_battle` with a single-
element `body_specs` list — the same code path already exercised on every
live-preview tick during setup) but full-length (`t_max` defaults to 300s,
not preview's 30s aiming cap) and reports a terminal result via
`sim/match.py`'s new `decide_solo_result(traj, player)`.

`decide_solo_result` does **not** reuse the two-body `decide_result`/
`_first_out` — it just reads the engine's own
`traj["bodies"][player]["death_t"/"death_cause"]`, which `simulate_battle`
already populates correctly for any stadium shape (via the shape-generic
`wall_probe`/topple checks — see `docs/box-stadium-acceptance-criteria.md`).
There is no "opponent" concept to decide between, so there's nothing left to
compute beyond what the engine already knows.

The pipeline also computes a `telemetry` summary inline
(`sim/telemetry.py`'s `analyze_body`, no subprocess) so the result carries
real behavior tells (revolutions, parked fraction, wall-zone time, path
length, peak speed) instead of a bare pass/fail.

## Criteria

1. **Pipeline round-trip** — a `"solo"` request with exactly one launch
   produces a valid `solo.json` (`result` + `telemetry` + `trajectory`); a
   request with zero or two launches is rejected loudly.
2. **Terminal-state correctness** — all four outcomes (`ring_out`,
   `sleep_out`, `topple`, `unresolved`) are reported correctly, cross-checked
   against the engine's own death fields on the same trajectory.
3. **Single-body physics parity** — a solo run's trajectory is byte-identical
   to calling `battle.simulate_battle` directly with the same one-element
   `body_specs` and `t_max` — solo mode adds no hidden physics of its own.
4. **No regression to `match`/`preview`** — both existing modes still produce
   their expected output shape after the pipeline changes (umbrella check).
5. **Telemetry integration** — the inline telemetry summary has no exceptions
   and reports fractions (`parked_fraction`, `wall_zone_time_fraction`) inside
   `[0, 1]`.
6. **Orbits/drift** — the top moves; it doesn't sit still (`mean_r > 8mm`,
   `std_r > 3mm`). Unchanged from the old heuristic model's check (`sim/
   score.py`'s `_crit1_orbits`) — a geometry fact about "did it travel",
   independent of which engine computed the trajectory.
7. **Spin decay is bounded** — a half-life exists, is not near-instant
   (>0.1s), and completes well before death (<=50% of `death_t`). The old
   heuristic's absolute 10-90s half-life band does NOT carry over: real
   aerodynamic drag torque calibrated so both Tier-0 references die inside
   `T_MAX=300s` (`K_DRAG_RESID=6e-4`, `params.py`) lands `t_half` around
   2-3s — the same drag coefficient governs decay rate and total lifetime
   together (`t_critical ~= 46*t_half` is a real physical constraint for
   this design, not an independently tunable knob), so a fast half-life
   alongside a slow death is the honest physical result, not a bug.
8. **Destabilizes within life, growth-based** — the top dies within `T_MAX`
   (doesn't spin forever) and instability genuinely grows toward death
   (mean lean in the final quarter of alive life exceeds the first
   quarter's, with margin). Deliberately NOT an absolute degree threshold
   like the old heuristic's "lean > 20deg in the final 2s": a `sleep_out`
   death (spin decays below `SPIN_TOPPLE`) can end at a much shallower lean
   than a `topple` death (lean itself exceeds `LEAN_TOPPLE`) while still
   showing real growth — both Tier-0 references die by `sleep_out` at 8000
   rpm, with growth ratios of 3.3x (PagodaCalm, to 26deg) and 1.5x (THE
   FIST, to a modest 7.8deg). Growth is the invariant that survives across
   both death causes; an absolute angle doesn't.
9. **I_spin response, reframed as decay resistance** — a 3x I_spin body
   shows at least 2x slower spin decay (`t_half` scales up). Reframed from
   the old heuristic's "tighter orbit" claim, which does NOT hold under
   real physics: orbit radius here is dominated by the bit-tip Coulomb
   drive (its own scored unit, `docs/drive-acceptance-criteria.md`)
   converting spin into translational travel, not by gyroscopic precession
   the way the old heuristic's `orbit_omega ~ lean/(I*spin)` formula
   assumed — measured, a 3x I_spin body's mean orbit radius barely moves
   (ratio 0.983, nowhere near a "tighter" 0.90 threshold). What real
   physics DOES guarantee directly, as a first-order relationship: 
   `k_drag_scale = mass/I_spin` multiplies the aero drag torque in
   `_rotational_torque`, so 3x I_spin measures as ~3x slower decay
   (`t_half` 1.96s -> 5.92s for PagodaCalm) — a real, designed
   relationship, not an emergent/coincidental one.
10. **Energy honesty** — total mechanical energy (rotational, via the real
    I1/I2/I3 tensor + wx/wy/spin through the shared `telemetry.mech_energy`
    helper `score_stadium.py`'s crit5 also uses; + translational +
    gravitational PE) never manufactures itself outside the wall zone (a
    conservative spring, excluded same as `score_stadium.py`'s crit5):
    bounded per-step rise and net loss over the run (`end <= start`).

## Why no COM-height-topple criterion (Phase 1a)

The old heuristic model's Unit-1 criterion 5 ("higher COM ratio topples
sooner") is deliberately NOT ported here. Per direct owner clarification
during the rigid-body port: that property is a **battle-perturbation**
effect — a taller top is fine spinning solo (genuinely more gyroscopically
stable with no disturbance), but becomes a liability once knocked off-axis
by a collision or wall strike, having to regain its spin axis through
friction or continue destabilizing. Solo mode has no perturbation to
recover from, so asserting "taller topples sooner" here would test the
wrong thing (and would likely fail, correctly, for the wrong reason). This
property is deferred to Phase 1b's collision-port gate, tested as a
perturbation-recovery hypothesis once two-body contact exists on the real
engine.

## Landed numbers (2026-07-06, PagodaCalm reference, bowl shape, 6000 RPM
launch, aim 20 deg, power 150mm/s)

- `result: {"result": "ended", "cause": "ring_out", "t_end": 5.59}`.
- Telemetry: 0.15 revolutions about center, 6.1% parked, 521.6mm path,
  166.9mm/s peak speed.
- Box-shape solo run (see box-stadium doc): same pipeline path, `arena_shape:
  "box"` threaded through unchanged.

## Changelog — 2026-07-19: Phase B — crit8 settle runs on the point-tip archetype

Settling ("sleeping top") is a tip-archetype behavior under the unified
contact model: a point/needle tip genuinely sleeps, while a flat tip now
rides its facet rim at a sustained working lean until it grinds down or
topples — the real flat-tip behavior. crit8's settle check therefore runs
on the reference body with a point-tip override (plus an absolute <3deg
late-life alternative — a tip that never leans past 4deg is asleep, and
the ratio test is noise there); the unmodified reference keeps the
dies-within-T_MAX check. crit10's energy ledger gained the lean-PE term
via telemetry.mech_energy + battle's new com_h_mm metadata (righting
previously read as a false 13% per-step energy rise).
