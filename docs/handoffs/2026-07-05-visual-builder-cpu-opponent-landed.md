# Handoff — visual combo builder + live launch preview + CPU opponent landed

Written 2026-07-05 (Fable 5 session) in reply to the owner's direct request:
a click-a-layer visual combo builder, live trajectory plotting while tweaking
launch angle/placement, and a CPU opponent that locks in first so the human
aims against its known path. All three landed this session. Gate:
`sim/score_builder.py` 5/5 PASS (`docs/builder-cpu-acceptance-criteria.md`);
full no-regression sweep of the prior seven gates green; headless autopilot
passes in both hot-seat and `P2=cpu` modes.

## Was live trajectory plotting too laggy? No — measured, not guessed

- One preview round-trip (fresh Python process spawn -> single-top battle.py
  sim at t_max 25s -> `preview_<P>.json` on disk) measures **~0.15 s** on this
  machine; the preview path never imports numpy/trimesh, which is where all
  the startup weight lives. The gate holds a < 1.0 s ceiling (criterion 5) so
  a regression that breaks the feels-live loop fails loudly.
- The shell re-simulates on every slider tweak behind a 0.25 s debounce with
  latest-wins semantics (dirty flag; refires after the in-flight run lands),
  so dragging a slider feels continuous. The old line stays up until its
  replacement arrives — no flicker to black.
- Part swaps are the heavy path (~1-5 s: mesh analysis + GLB export, mostly
  shared-volume I/O) and sit behind the modal busy panel, same as folder
  loads always have. Part-picking is a discrete click, so this reads as
  "assembling…" rather than lag.

## What landed where

- `sim/builder.py` — flattens `combo.py scan` output into the builder's shape:
  three flat case-insensitively-alphabetical layers (blades/ratchets/bits),
  absolute paths baked in (Godot-spawned pipeline processes run from an
  arbitrary cwd — this bit us once, see below), per-part PNG thumbnails
  (matplotlib Agg painter's-algorithm render, no GL, part colors identical to
  the GLB material mapping so the grid matches the scene), the generated
  STANDARD ratchet always on offer (`file: null`), and `cpu_build` — the
  seeded deterministic CPU chooser (documented `CPU_LAUNCH_RANGES`, retries
  incompatible picks on the same rng stream so determinism survives corpus
  quirks). Deliberately dumb per scope: no learning, no opponent modeling.
- `sim/arc_pipeline.py` — three new modes: `catalog` (corpus -> builder
  catalog + thumbs), `build` (parts -> combo folder -> that player's
  props/stats/GLB; incompatible pairing = `ok: false`, no leftovers),
  `cpu_pick` (seed -> `cpu_<P>.json` spec + setup artifacts).
- `sim/combo.py` — `build` refactored into importable `build_combo` (raises
  `IncompatibleCombo`/`ValueError`) + a CLI wrapper with the old exit codes.
- `godot/scripts/BuilderPanel.gd` (new) — the overlay grid UI. Pure
  rendering/input; Main.gd owns all pipeline calls.
- `godot/scripts/Main.gd` — "Build a combo…" in setup (corpus picked via the
  existing FileDialog on first use); setup-phase ghost of the loaded top at
  its rim spot, moved live with the position slider; debounced auto-preview
  (the manual preview button is gone); title gains "Battle the CPU"; CPU
  flow: cpu_pick -> its solo path drawn in P2 red during P1 setup (deliberate,
  documented exception to hidden-setup — the mode's entire point) -> P1 locks
  -> match as usual. Autopilot accepts `P2=cpu` (fixed seed 7) and also
  exercises the builder overlay + CPU line draw.

## Traps hit this session (don't re-hit them)

- **Godot's global class cache doesn't know new `class_name`s in headless
  runs.** Referencing `BuilderPanel` as a type in Main.gd parse-failed
  headless (cache only refreshes on an editor scan). Fix pattern: `const
  BuilderPanelScript := preload(...)` and type the var as `Control`. Prefer
  preload for any future new class referenced across scripts.
- **Catalog paths must be absolute.** `combo.py scan` run from the repo root
  with a relative `--corpus` stores relative paths; the Godot-spawned
  pipeline resolves them from Godot's cwd and the CPU build failed with
  "blade source not found". `build_catalog` now abspaths everything it emits.
  If you see path-not-found from a catalog consumer, regenerate the catalog
  (`mode: "catalog"` request) before debugging deeper.
- The `divide by zero in matmul` RuntimeWarnings spammed on stderr are a
  macOS/Accelerate numpy quirk hit by `analyze.py` and `builder.py` on some
  meshes — harmless (values come out finite; loader validation still passes)
  but noisy. Not chased this session.

## What's still open (unchanged priorities from the 2026-07-05 pool-corpus doc)

1. **The SwitchPro calibration pass is still the highest-leverage sim work** —
   unblocked, unstarted, don't let it sit a third session (see
   `docs/handoffs/2026-07-05-pool-corpus-unblocked-next-steps.md` item 1).
2. Builder UX niceties deferred: no stat-panel preview inside the builder
   overlay before assembling, no search/filter box (59 blades is one
   scroll), no persistent library of assembled combos across sessions
   (runtime/combos/ persists but isn't listed in-app).
3. CPU difficulty is one knob away if wanted later: bias `cpu_launch` ranges
   or pick parts by stats instead of uniformly — still scripted, still in
   scope, just not built.
