# Solo Sim Mode — Acceptance Criteria

Gate: `sim/score_solo.py` (exit 0 iff all five criteria pass). Mirrors
`docs/wall-recoil-acceptance-criteria.md`'s format and rigor for a smaller,
non-Unit feature.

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

## Landed numbers (2026-07-06, PagodaCalm reference, bowl shape, 6000 RPM
launch, aim 20 deg, power 150mm/s)

- `result: {"result": "ended", "cause": "ring_out", "t_end": 5.59}`.
- Telemetry: 0.15 revolutions about center, 6.1% parked, 521.6mm path,
  166.9mm/s peak speed.
- Box-shape solo run (see box-stadium doc): same pipeline path, `arena_shape:
  "box"` threaded through unchanged.
