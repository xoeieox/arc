# Visual Combo Builder + CPU Opponent — Acceptance Criteria

Gate: `sim/score_builder.py` (exit 0 iff all five criteria pass). This gates
the Collider side of two shell features: the click-a-layer visual combo
builder and the "dumb" scripted CPU opponent (the opponent explicitly named
in `docs/playable-state-scope.md`'s beyond-Unit-4 tier — a seeded parameter
chooser, NOT a learning/adaptive system; that stays out of scope).

## The hermetic corpus rule

The gate generates its own tiny SYNTHETIC corpus (original procedural meshes
— disks, rings, cones — in the standard pool layout) in a temp directory and
scores against that, never against `Community Designs/` or any other local
third-party corpus. Two reasons: the gate must run on a machine with no local
corpus, and gate code/output must never contain third-party design names
(zero-bundled-designs invariant). All gate artifacts (part catalog, builder
catalog, thumbnails, built combos) are written to the temp dir — a gate run
never touches the player's real `runtime/` catalog.

## The player-facing contract being gated

The shell (Godot) lets a player click a layer (blade / ratchet / bit), pick a
part from a visual grid, assemble the stack, and immediately see their top and
its live-updating launch trajectory. In CPU mode the CPU locks in a combo and
launch first, its solo path is drawn, and the human aims against that known
path — a deliberate, documented exception to the hidden-setup rule. The gate
holds the Python half of that contract:

1. **Alphabetical visual catalog.** `builder.build_catalog` produces the three
   flat layers (`blades` / `ratchets` / `bits`), each sorted case-insensitively
   by display name, each entry carrying an existing, non-empty thumbnail PNG,
   with the generated STANDARD ratchet always on offer (`file: null`).

2. **Build round-trip through the standard pipeline.** A `mode: "build"`
   pipeline request on catalog parts yields a combo folder plus that player's
   `props_/stats_/top_*.glb` artifacts, and the props re-validate through the
   standard BYO loader (`match.load_top`). No builder-only physics path.

3. **Impossible pairings fail loudly.** An off-origin blade (print-layout
   export) in a `mode: "build"` request exits nonzero with `ok: false` in
   `status.json` and leaves NO combo folder behind. "Some pairings are
   impossible" is the intended outcome, never a silent wrong-physics build.

4. **CPU pick is deterministic, bounded, and valid.** Same seed + same catalog
   -> byte-identical combo choice and launch parameters (replay guarantee).
   Across seeds there is real variety (>= 2 distinct part sets in 8 seeds).
   Every launch parameter lies inside the documented `CPU_LAUNCH_RANGES`
   (aim expressed as inward ± the documented offset), and the assembled CPU
   combo folder passes `match.load_top`. Incompatible picks are retried
   deterministically, so corpus quirks never break the guarantee.

5. **Live-preview latency budget.** One full preview pipeline invocation
   (fresh process spawn -> `status.json`) completes in **< 1.0 s** (best of
   3). The shell's debounced live trajectory replot leans on this; measured
   ~0.15 s on the dev machine, so 1.0 s is the feels-live ceiling with
   headroom for slower disks — if this regresses past 1 s, the live-tweaking
   feature is broken even though nothing crashes.

## Anti-gaming self-tests (run first; SCORER ERROR aborts the gate)

- The sortedness detector must flag a deliberately unsorted name list.
- The launch-range detector must flag a deliberately out-of-range launch.
- The thumbnail check must flag a catalog entry pointing at a missing PNG.
