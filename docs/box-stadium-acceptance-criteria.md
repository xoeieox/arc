# Rectangular Box Stadium — Acceptance Criteria

Gate: `sim/score_box_stadium.py` (exit 0 iff all seven criteria pass). Mirrors
`docs/wall-recoil-acceptance-criteria.md`'s format and rigor for a smaller,
non-Unit feature. Criterion 7 (added 2026-07-13) verifies the corner-trap fix
described in this doc's changelog below.

## The failure this exists to prevent

The stadium was hardcoded circular: `dish_slope`/`dish_height` and every wall
computation in `sim/battle.py` reduced position to a scalar radius `r =
hypot(x,y)` and a radial unit normal. A rectangular box (flat floor, vertical
walls — useful for isolating wall-recoil/tip-drive behavior from the bowl's
dish curvature, and for solo diagnostic testing) needed either a duplicate
physics path per shape, or silent circular-geometry bugs if bolted on
carelessly (e.g. reusing the bowl's ring-out radius against a box's corners,
which sit farther from center than any circular boundary would allow).

## The model (`sim/battle.py`)

`STADIUM_SHAPE` (`params.py`, default `"bowl"`) selects the arena geometry.
`dish_slope(r, params)`/`dish_height(r, params)` return `0.0` unconditionally
for `"box"` — the floor is flat everywhere, which alone zeroes the in-plane
gravity pull (step 2c) and the slope-tilt component of lean/grip
(`_update_lean`, `contact_tilt_factor`) with no other code path needed. The
wall/boundary math is generalized behind two shape-dispatching helpers:

- `is_out_of_bounds(x, y, params)` — has this point left the arena? Bowl:
  `hypot(x,y) > R_OUT_MM`. Box: past `BOX_HALF_X_MM`/`BOX_HALF_Y_MM` by more
  than `BOX_OUT_MARGIN_MM` on either axis.
- `wall_probe(b, params)` — `(in_zone, e_x, e_y, depth, out_of_bounds)`. Bowl:
  radial, as before. Box: the larger of `|x| - HALF_X` / `|y| - HALF_Y` picks
  the nearest wall's axis-aligned outward normal and penetration depth.

The existing strike / resting-spring / spin-scrub impulse physics
(restitution, spin scrub budget, climb-to-ring-out) is unchanged — it now
reads `(e_x, e_y, depth, in_zone, out_of_bounds)` instead of bowl-only
variables, so the same physics applies to both shapes.

**Scope boundary:** box shape is supported for `preview`/`solo` pipeline modes
only. `sim/match.py`'s two-body `decide_result`/`_first_out` are called
directly with bare scalars by `sim/score_match.py`'s gated self-tests and do
their own circular ring-out recomputation as an early-detection cross-check —
making them shape-aware without breaking that signature is a separate, smaller
follow-up. `sim/arc_pipeline.py`'s `"match"` mode rejects `arena_shape: "box"`
loudly rather than risk a wrong result.

## Criteria

1. **Flat-floor honesty** — `dish_slope`/`dish_height` return exactly `0.0` at
   every tested radius when `STADIUM_SHAPE == "box"` (vs. nonzero for `"bowl"`
   at the same radius).
2. **Wall recoil on both axes** — a strike-range launch toward the +X wall and
   a separate one toward the +Y wall both lose energy (outgoing radial speed
   < incoming) and reflect inward — the same physics as the bowl gate, proven
   on two independent wall normals (not just one axis by coincidence).
3. **Ring-out reachable** — a fast launch crosses the box's out-of-bounds
   margin and the engine records `death_cause == "ring_out"`.
4. **No-op well inside the box interior** — a near-center, quiet body produces
   zero wall strikes and an unaffected trajectory regardless of
   `WALL_RESTITUTION` (mirrors the bowl gate's criterion 5).
5. **Bowl-shape regression isolation** — with `STADIUM_SHAPE` left at its
   default (`"bowl"`), `score.py`/`score_collision.py`/`score_wall.py`/
   `score_stadium.py` all still pass (umbrella re-run) — the box addition
   didn't perturb the existing circular gates.
6. **Match-mode guard** — `arc_pipeline.run()` with `mode: "match"` and
   `arena_shape: "box"` raises loudly rather than producing a result.
7. **Corner normal is smooth** (added 2026-07-13) — sweeping a body's
   position across a box corner's `dx==dy` line, `wall_probe`'s wall normal
   varies continuously (worst single-step jump <10deg, exactly 45deg at the
   crossing) instead of discontinuously flipping between a pure-X and
   pure-Y normal — see this doc's changelog for the corner-trap bug this
   catches.

## Landed numbers (2026-07-06, BOX_HALF_X_MM=260, BOX_HALF_Y_MM=170,
BOX_OUT_MARGIN_MM=20, PagodaCalm reference)

- X-wall strike (150 mm/s launch along +X): v_r 155.6 -> -70.0 mm/s (55% lost).
- Y-wall strike (150 mm/s launch along +Y): v_r 152.4 -> -68.6 mm/s (55% lost).
- Ring-out (1000 mm/s launch): `death_cause=ring_out` at t=0.30s.
- No-op (quiet launch, needle tip): zero strikes under both restitution values,
  identical trajectories.
- Umbrella (`score.py`, `score_collision.py`, `score_wall.py`,
  `score_stadium.py`) all re-run PASS with `STADIUM_SHAPE` at its bowl default.

## Changelog — 2026-07-13: corner-trap fix

Playtest feedback (direct owner report, high-recoil blade testing): tops wedged
into a corner of the box stadium got stuck instead of recoiling out. Root
cause: `wall_probe`'s box-shape branch picked ONE wall's axis-aligned normal
via a hard `dx >= dy` comparison — in the corner region (past BOTH walls at
once), a top sitting near the `dx==dy` boundary would flip between a
purely-X and purely-Y normal from one substep to the next (whichever
penetration was marginally larger that instant), each strike consuming
energy (inelastic recoil, spin scrub) without ever accumulating a clean
escape impulse along the actual diagonal a real corner would push it. Fixed
by treating the corner region (`dx>0 and dy>0`) as a rounded corner post:
Euclidean distance from the corner point, normal pointing diagonally away
from it, varying smoothly as the body moves (verified: a body 5mm past both
walls now gets a clean 45deg normal, and nearby positions vary by <1deg
rather than snapping between 0deg and 90deg). Flat-wall regions (only one of
dx/dy positive) are unchanged. All 6 criteria + the bowl-regression umbrella
still pass.

## Changelog — 2026-07-19: Phase B — crit2 strike launches 150 -> 350 mm/s

On the flat box floor the unified model's slip friction stops a 150mm/s
launch ~20mm from the spawn; 350mm/s reaches both walls inside the strike
window (measured arrivals 178/243 mm/s). No criterion logic changed.
