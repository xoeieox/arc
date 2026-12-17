# Arc — CLAUDE.md

Arc is a 3D battling-tops physics game and the flagship product of the Inertia platform.
Zephyr attribution PoC: CAD/STEP fork-lineage is the attribution primitive (fork a top
design, print it, attribution routes along the fork graph).

Inertia = the registry/platform. Collider = the open-source physics sim (this repo's
Python engine, the developer surface). Arc = the game that uses Collider.


**Mandate for autonomous build agents (Fable 5 or otherwise):** push the physics engine
and game as far toward a genuinely playable state as reasonably possible, using the
per-unit acceptance-criteria docs as objective, unsupervised stopping conditions — do not
stall waiting for a human between checkpoints, but do not invent scope beyond what a
checkpoint doc or `docs/playable-state-scope.md` covers either. That scope doc also holds
the explicit do-not-build list (Zephyr/attribution, the Inertia registry, payments,
multiplayer, additional game modes) — check it before starting work that isn't obviously
one of the four units below.

**Push to `origin/main` by default after landing gated work.** This repo lives on a
shared volume the human doesn't poll for local-only commits, so a commit that stays local
is invisible to them. Once a unit/feature's own gate script(s) pass and any umbrella
no-regression check is green, `git push origin main` in the same turn — don't wait to be
asked. Still never force-push, and still hold off entirely on work that hasn't cleared
its gate.

---

## Architecture invariants (hard rules)

**Python handles ALL physics.** No game-engine physics. No rigid-body solver from Godot.

- `sim/precompute.py` — STL combo folder -> `{mass, I_spin, com_height_ratio, r_theta[360]}`
- `sim/simulate.py` — props JSON -> ODE integration -> trajectory JSON
- `sim/score.py` — trajectory JSON -> pass/fail on the 5 feels-real criteria
- These three form the **Collider** open-source tool. Headless-testable, no Godot required.

**Godot handles rendering and input ONLY.** It reads trajectory JSON and visualizes.
It DOES NOT compute physics, apply forces, or own game state. The feel gate is:
run Python sim -> Godot visualizes it -> does it look alive?

**Combo manifest = folder of STL parts + material inferred from filenames.**
`metal`/`steel`/`iron` etc. in the filename -> steel (7.85 g/mm³), else plastic (1.20 g/mm³).
Parts share a CAD coordinate origin - NO per-part alignment logic. Validated on two real designs.
One documented carve-out (2026-07-09): a *raw category-pool* drop (separate Blade/Ratchet/Bit
folders, each exported in its own print frame — e.g. a blade sitting ~1780mm off in Z from the
bit/ratchet) does NOT share an origin, so `combo.align_pool_stack` drops each role GROUP onto the
shared floor (tip near z=0, XY-centered) at build time — gated on the per-role min-Z spread
(`POOL_ZSPREAD_MM`), a strict no-op for already-shared-origin parts, and never registering parts
*within* a group. It bakes shared-origin STL to disk, so `simulate`/`battle`/`analyze` still only
ever see shared-origin parts (the invariant holds downstream). Gated by `score_builder.py` crit 6.

**No direct Anthropic API.** All LLM calls go through `call_claude_cli()` / ClaudeQueue if
ever needed. No `ANTHROPIC_API_KEY` in scripts.

**Arc ships with zero bundled top designs.** No STL/STEP files are packaged as game
assets, committed as shipped content, or referenced by name (design name, filename, or
in-repo path) in any UI copy, code, or commit history that ships. Arc only knows how to
*load* a combo-folder path at runtime — a local filesystem path today; pointing at an
external registry is future Inertia-platform work, not this repo's job. This is a
deliberate IP boundary, not a missing feature: Inertia never distributes, hosts, or
touches any specific third-party design, so a community member who wants to battle
battling-top-adjacent homages loads their own files locally and Inertia is never in that
chain. `Community Designs/` in this repo is a **local, gitignored dev/test corpus** (real
community-contributed STLs spanning a wide range of geometry) for exercising
`analyze.py`/`precompute.py` during development and validating Units 2-4 across variety —
it is never bundled into a build. Checked-in *derived* calibration numbers (e.g. the
Tier-0 table below, or a future Reference-B `r_env` fixture) are fine — they're
precomputed numbers, not the original mesh, and existing reference names (PagodaCalm, THE
FIST) are original community-designer names, not trademarked product names. The one hard
line: never check in or ship anything that names the actual trademarked product line
(e.g. no "battling-top", "Burst Evolution", "MFB" strings in shipped code/copy/filenames).

Same rule applies to `Calibration Data/` (also local, gitignored) — real measured
friction/inertia/collision data contributed by community collaborator SwitchPro, pulled
from their live spreadsheet. Unlike `Community Designs/`, this data's cell *contents*
(not just filenames) are full of real third-party names — actual battling-top part names AND
licensed-crossover character names (licensed character names) AND manufacturer brand names (Takara
Tomy / "TT", Hasbro). Treat every one of those strings the same as the franchise name itself:
fine to read/compute against locally, never to surface in shipped code, UI copy, logs, or
commit messages. See `Calibration Data/SwitchPro/README.md` for what each sheet is for.

---

## Tier-0 reference numbers (do not author these — read from geometry)

Established 2026-06-30 via combo analysis (`sim/analyze.py`, the properties analyzer);
re-derived 2026-07-06 after the contact-envelope band-limit fix (changelog below):

```
                    PagodaCalm    THE FIST
  parts                    4           3
  total mass            44.6g        99.6g
  I_spin             1.568e+04   4.716e+04 g*mm^2
  roundness              0.057       0.107
  contact lobes              8           5
  COM height ratio       0.239       0.279
  bit tip                 flat     unknown
```

PagodaCalm = light grounded smooth defender. THE FIST = heavy spiky high-stamina attacker.
Archetype separation is clean. These numbers are the ground truth for sim parameter tuning.

Note (2026-07-03): THE FIST's local folder now holds only 3 STLs — its bit STL went
missing after the original 4-part table was derived (4 parts / 101.5 g / flat bit then vs.
3 parts / 99.6 g / bit unknown from today's geometry; all sim-relevant props agree within
~2%). The table above and the checked-in Reference B fixture (`props_ref_b.json`) are the
3-part derivation.

Changelog 2026-07-06 — contact-envelope band-limit: `r_theta_envelope` now keeps only
circular harmonics 0-24 of the 360-bin contour (`R_ENV_HARMONICS_MAX` in
`sim/analyze.py`). The raw per-degree max collapsed every Z-height with zero smoothing,
so internal CAD ribbing manufactured phantom teeth (THE FIST read 18 lobes for what is
visibly 4 scroll wings; a corpus attacker read 41+). PagodaCalm's genuine 8-tooth crown
is unchanged by the fix — that invariance, plus lobe-count stability across cutoff
choices, is how the treatment was selected (Z-band restriction measured *worse*:
fewer vertices per bin = a more jagged max; moving-average/Gaussian smoothing erode the
clean reference's roundness). Because `battle.py` consumes this exact array for contact,
the fix also hard-bounds the contour's angular frequency content — the enabler for
high-RPM collision convergence (the 0-20,000 rpm launcher target).

`sim/analyze.py` is the properties analyzer: point it at one or more combo folders
(each a directory of STL parts) and it derives mass, I_spin, COM height ratio, and the
r(theta) contact envelope directly from geometry — no authored stats. `sim/precompute.py`
wraps it to produce `props.json` for the simulator. Install deps from `requirements.txt`
first (`numpy`, `trimesh`, `matplotlib`).

---

## Build order (riskiest first)

1. **Unit 1 - Feel Gate** — LANDED 2026-06-30 (PR #1 merged, 5/5 criteria PASS). ONE top in
   a bowl; spin/orbit/decay/topple. Headless score + Godot shell. Params re-tuned
   2026-07-03 to hold for BOTH Tier-0 references (see `props_ref_b.json`).
2. **Unit 2 - Two-body collision** — LANDED 2026-07-03 (5/5 PASS, `sim/score_collision.py`).
   `sim/battle.py`: r(theta) contour contact, knockback impulse, budgeted gear-mesh
   spin-steal, per-body m/I drag. Gate: `docs/unit-2-acceptance-criteria.md`.
3. **Unit 3 - Win conditions + loop** — LANDED 2026-07-03 (5/5 PASS, `sim/score_match.py`).
   `sim/match.py`: ring-out/sleep-out/topple, documented tie-break, BYO load contract,
   deterministic replay. Gate: `docs/unit-3-acceptance-criteria.md`.
4. **Unit 4 - Derived-stats panel** — LANDED 2026-07-03 (4/4 PASS, `sim/score_stats.py`).
   `sim/stats.py`: every stat from props via documented STAT_DEFS formulas. Gate:
   `docs/unit-4-acceptance-criteria.md`.
5. Beyond Unit 4 — IN PROGRESS: Godot 1v1 match app landed (hot-seat hidden setup with
   own-trajectory preview, real-geometry GLB rendering, slow-mo/free camera/replay,
   collision-event framing); `sim/combo.py` mix-and-match builder over the local corpus
   (31/33 blade sets accept a standard bit). Bit-tip Coulomb drive LANDED 2026-07-03
   (6/6 PASS, `sim/score_drive.py`): tip geometry measured from the bit mesh converts
   spin into sustained travel — tops wander their whole life instead of parking after
   launch; point/flat/rubber tips trade stamina for mobility (battle.py only,
   simulate.py frozen). Wall recoil LANDED 2026-07-03 (5/5 PASS, `sim/score_wall.py`):
   rim strikes recoil inelastically + scrub spin; ring-out preserved. Gates:
   `docs/drive-acceptance-criteria.md`, `docs/wall-recoil-acceptance-criteria.md`.
   Stadium physics LANDED 2026-07-03 (6/6 PASS, `sim/score_stadium.py`): the bowl is
   IN the model — sloped dish under a real gravity vector (the same surface Arena.gd
   renders); orbits, wall-riding, slope tilt and spiral-in emerge from dynamics, and
   telemetry assertions are wired into the gate so "passes but looks dead" can't
   recur (`docs/stadium-acceptance-criteria.md`; before/after numbers in
   `docs/handoffs/2026-07-03-stadium-physics-landed-reply.md`). `sim/telemetry.py`
   reads behavior tells (revolutions, parked fraction, radial occupancy, events) off
   any trajectory headless. `combo.py build` now always yields a bit -> ratchet ->
   blade stack: `--ratchet <stl>`, or a generated original standard ratchet when the
   design lacks one. Visual combo builder + CPU opponent LANDED 2026-07-05 (5/5 PASS,
   `sim/score_builder.py` — hermetic gate on a generated synthetic corpus, no local
   third-party designs touched): `sim/builder.py` flattens the corpus scan into an
   alphabetical blade/ratchet/bit catalog with per-part PNG thumbnails (headless
   matplotlib painter's render, part colors matching the GLB materials); Godot's
   BuilderPanel is the click-a-layer thumbnail grid; setup shows the loaded top as a
   ghost at its rim spot and re-simulates the player's own trajectory LIVE on every
   slider tweak (debounced 0.25s; one preview round-trip measures ~0.15s). CPU mode
   ("Battle the CPU"): `builder.cpu_build` is a seeded deterministic scripted chooser
   (bounds in `CPU_LAUNCH_RANGES`, non-learning by scope) that locks in first; its
   solo path IS drawn while the human aims — a deliberate, documented exception to
   the hidden-setup rule (aiming against a known path is the mode's point). Gate:
   `docs/builder-cpu-acceptance-criteria.md`; autopilot arg `P2=cpu` smoke-tests the
   flow. Contact-physics pass LANDED 2026-07-06: a "gear-tooth strike" term in
   `battle.py`'s collision resolution feeds spin and contour shape directly into the
   knockback impulse (previously spin only fed tangential friction/spin-steal, so a
   lobed high-RPM "attacker" hit no harder than a smooth slow top at the same closing
   speed) — gated in `docs/unit-2-acceptance-criteria.md`'s changelog. Stadium resized
   larger diameter / shallower walls / no ledge (`R_BOWL_MM` 80->160, `BOWL_WALL_SLOPE`
   0.9->0.5, `WALL_LEDGE_SLOPE`->0), per direct design request rather than a gate
   failure — changelogs in `docs/stadium-acceptance-criteria.md` and
   `docs/wall-recoil-acceptance-criteria.md` cover the geometry and the knock-on retunes
   (spawn radius, tilt/profile constants, one widened energy-honesty tolerance with a
   documented root cause). RPM-ceiling pass LANDED 2026-07-06 (all 8 gates green):
   contact-envelope band-limit in `analyze.py` (see Tier-0 changelog above) +
   contact-gated substep refinement in `battle.py` (`CONTACT_ROT_MAX_DEG`; single-body
   sims/preview never gate) — collision impulse distributions now converge 0-20,000 rpm
   (shipped vs 2x-refined within 0.6%; 20s battle at 20k rpm = 5.5x realtime); honest
   refits: `K_LOBE_SPIN` 0.015->0.004, `K_LOBE_REST` 3.0->1.0, spin-steal now
   impulse-proportional (`K_STEAL_LEVER_MM` replaces time-rate `K_STEAL`) — changelog in
   `docs/unit-2-acceptance-criteria.md`, evidence in
   `docs/handoffs/2026-07-06-contact-envelope-noise-and-rpm-ceiling-reply.md`.
   In-game rpm caps raised 2026-07-06 (the flagged follow-up): Main.gd spin slider
   0-20000 rpm (default 8000 — competitive play runs 8-10k), `CPU_LAUNCH_RANGES`
   spin_rpm 5000-14000 (casual-to-practiced band, still shy of the degenerate 0 and
   expert-only 20k ends). Verified: preview round-trip 0.12-0.14s at 20k rpm (single-
   body sims never contact-gate, so the crit-5 budget holds untouched); 0-rpm launch
   degrades gracefully (instant topple, no crash); headless Tier-0 match ladder
   3k/8k/14k/20k all resolve by topple with rpm buying mobility (path 19m->49m, mean
   orbit radius 84->128mm) and fewer-but-bigger hits (94->17 collisions); match sim
   cost at the extremes runs 1.1-2.6x realtime, so the busy panel can sit ~30-60s on
   a 20k-rpm match — cosmetic follow-up if it ever matters. Physics tuning surface
   LANDED 2026-07-06 (5/5 PASS, `sim/score_tuning.py`), per direct owner request —
   hand the dials to the community (SwitchPro et al.) instead of another agent-side
   retune: `sim/tuning.py` catalogs all 39 hand-tunable battle constants (5 groups;
   solver/stability knobs deliberately blocklisted) with ranges + descriptions; a
   config is a per-run JSON overlay — params.py never changes, defaults stay
   gate-authoritative, empty/default configs replay bit-identical (gate crit 2).
   Godot: SettingsPanel.gd (title "Physics Tuning…" / setup "Tuning…") with
   save/load/share configs in gitignored `tuning/` (+`_active.json` autosave-restore;
   autopilot ignores it), live preview re-sim on every tweak, Arena re-syncs its dish
   render to stadium dials (`Arena.apply_geometry`), spawn spots scale with bowl
   radius. Pipeline: `"tuning"`/`"tuning_file"` on any request + `tuning_spec` mode;
   headless `battle.py`/`match.py --tuning`. Gate encodes the two motivating
   complaints directionally (recoil dials must land a >=1.10x harder first hit;
   drive dials must beat default travel by >=1.10x incl. late-life). Docs:
   `docs/tuning-acceptance-criteria.md`, `docs/tuning-guide.md` (the tuner handoff).
   Ratchet side/core composability LANDED 2026-07-06 (`sim/score_builder.py`
   still 5/5, no regression): the real "X-series STL" ratchet pool ships each
   numbered tooth-pattern side (0-9) and each height-code core (50/60/70/80,
   taller code = taller core) as separate physical meshes, concentric at the
   same CAD origin (verified: no per-part alignment needed, matches the
   existing multi-piece-ratchet convention "M-85" already used). `sim/combo.py`
   now cross-multiplies every side against every core into named `<side>-
   <core>` catalog entries (e.g. "4-50") reusing `build_combo`'s existing
   `ratchet_src`-as-file-list path — no mesh-merge step required. Fixed a
   latent bug in `BuilderPanel.gd` (`_on_assemble`) that only ever sent a
   multi-piece ratchet's first file, silently dropping the second piece; this
   affected the pre-existing "M-85" 2-piece ratchet too, not just the new
   side/core pairs. All 36 side x core pairs build and validate cleanly
   against a real blade+bit; taller cores measurably raise mass and COM height
   as expected.
   Solo sim mode + rectangular box stadium LANDED 2026-07-06 (direct request,
   pairs with the tuning panel as a lightweight "see what a change did"
   moment): a new `"solo"` `arc_pipeline.py` mode launches ONE top alone —
   no opponent, no win condition — reusing the same single-body
   `battle.simulate_battle` path the live setup preview already exercises,
   just full-length (300s) instead of preview's 30s aiming cap.
   `match.py`'s new `decide_solo_result` reports terminal state (ring_out/
   sleep_out/topple/unresolved) straight off the engine's own death fields —
   deliberately NOT the two-body `decide_result`/`_first_out`, which stay
   untouched to protect the Unit-3 gate. The result screen shows telemetry
   tells (`sim/telemetry.py`, computed inline) instead of a winner/loser.
   Alongside it, `battle.py` gained a second stadium shape: `STADIUM_SHAPE`
   ("bowl", default, unchanged, or "box") — a flat rectangular floor with
   vertical walls, useful for isolating wall-recoil/tip-drive behavior from
   the bowl's dish curvature. `dish_slope`/`dish_height` return 0
   unconditionally for box, which alone zeroes the in-plane gravity pull and
   slope-tilt lean everywhere downstream; the only new physics is a
   shape-dispatching `wall_probe`/`is_out_of_bounds` pair in `battle.py`
   generalizing the old radial-only wall math to a nearest-wall-normal probe,
   with the existing strike/spring/spin-scrub impulse code untouched. Box
   shape is solo/preview only — `match.py`'s decider is called with bare
   scalars by `score_match.py`'s gated self-tests and can't be made
   shape-aware without risking that gate, so `arc_pipeline.py`'s `"match"`
   mode rejects `arena_shape: "box"` loudly. Godot: `Main.gd` gets a third
   title-screen mode ("Solo Test", a `solo_mode` flag orthogonal to
   `vs_cpu`) with a setup-panel box-stadium checkbox and a no-winner result
   screen; `Arena.gd` renders a flat floor + perimeter wall/rectangle
   boundary for box shape (`bowl_height` returns 0 for box, so every
   existing caller — TopBody pose, ghosts, collision markers, camera framing
   — keeps working unchanged). New gates: `sim/score_solo.py` (5/5, docs/
   solo-mode-acceptance-criteria.md) and `sim/score_box_stadium.py` (6/6,
   docs/box-stadium-acceptance-criteria.md, umbrellas the bowl-shape gates
   to prove isolation). All 11 gates green; headless autopilot smoke-tested
   both the existing hot-seat flow and the new `MODE=solo` flow.
   Analysis card LANDED 2026-07-06 (6/6 PASS incl. Tier-0 reference check,
   `sim/score_card.py`), per `docs/handoffs/2026-07-06-design-analysis-card.md`:
   `sim/render_card.py` turns ANY part or combo (folder of 1..N STLs, or a
   single .stl) into a shareable 5:7 card PNG — painter's-algorithm hero
   render, voxel mass-distribution heatmap (trimesh surface voxels + numpy
   flood-fill interior + trilinear splat; per-part voxel mass normalized to
   the true mesh mass so analyze.py stays ground truth), Unit-4 stat bars via
   `stats.compute_stats`, per-part breakdown (multi-piece side/core ratchets
   read as one logical layer), and an APPROXIMATE type badge
   (attack/defense/stamina/balance) anchored ONLY to the two Tier-0
   references (`TYPE_CALIBRATION` in render_card.py — the single tunable
   surface; re-anchoring as physics calibration matures is expected and
   doesn't need re-gating). Canonical pose = precompute's odd-one-out
   principal-axis routine (refactored into `spin_axis_align_transform`,
   behavior-identical) applied ONCE to the whole assembly — parts render
   exactly where their files put them, no per-part registration. Pipeline:
   new `"card"` mode on `arc_pipeline.py` (`path` = folder or .stl) writes
   `card_<name>.png` + `.json`. Cards land in gitignored `runtime/cards/` —
   derived from locally-loaded designs, never bundled (zero-bundled-designs
   invariant). Gate: `docs/card-acceptance-criteria.md`.
   Testing-QoL pass + pooled-combo fix LANDED 2026-07-09 (all 12 gates green;
   Godot hot-seat/solo/CPU autopilot smoke all OK), per direct owner request:
   (E) **combo building fixed** for raw category-pool drops (the local
   `X-series STL/` `.obj` corpus) — the `.obj->.stl` conversion was never
   broken; the pooled parts are each exported in their OWN print frame (a blade
   sitting ~1780mm off in Z from the bit/ratchet), so mixing them failed the
   shared-origin assembly check. `combo.align_pool_stack` (called in
   `build_combo` before validation) drops each role GROUP onto the shared floor
   (tip near z=0, XY-centered), gated on the per-role min-Z spread
   (`POOL_ZSPREAD_MM=60`) so it is a strict no-op for shared-origin designs and
   bakes shared-origin STL to disk (the invariant holds downstream — see the
   carve-out note under "Architecture invariants"). This reuses the exact
   "each part tip-near-0" convention `analyze.py`/`_assemble_render_offsets`
   already handle, so no analyze/precompute change was needed; the earlier
   plan's non-watertight mass fallback was dropped after measuring 0
   degenerate-volume parts across the 221-part pool (would have been dead code
   risking the byte-exact Tier-0 refs). New `arc_pipeline.py` `"convert"` mode
   batch-normalizes a raw `.obj` pool via the existing `_ensure_stl_pool`. Gate:
   `score_builder.py` crit 6 (`crit6_pool_zstack`, isolated Z-separated synthetic
   corpus + anti-gaming self-test). (A) loaded design/combo + stadium shape now
   **persist across runs within a session** (Main.gd: `_start_setup` keeps
   `loaded` when the path is unchanged and `runtime/props_<P>.json`/stats/GLB
   survive, re-stands the ghost, and stops force-resetting `solo_arena_shape`
   except back to bowl for 1v1/CPU where box is unsupported). (B) **drag the top
   anywhere in-bounds**: `_input` ray-picks the arena surface (`_ray_to_surface`,
   bowl shallow-plane + box floor), stores a `pos_x/pos_y` launch override that
   beats the rim-angle slider (cleared when the slider moves / on CPU pick /
   re-pick), and suppresses camera orbit while dragging the active ghost. (C)
   **comet trajectory highlight**: `TrajectoryLine.show_trajectory` gained a
   `head_position` arg (whitened + alpha-fading window around the head) — anchored
   at the launch spot while aiming, and a per-body battle trail follows the live
   top during playback. (D) **UI auto-scales**: `project.godot` canvas_items
   stretch + HiDPI, an auto window-fit on launch, and a manual UI-scale slider in
   SettingsPanel (persisted in `user://ui.cfg`, kept OUT of the physics tuning
   snapshot). Interactive B/C/D need a visual check (headless can't render them).
   Pre-existing (NOT from this pass, noted for later): `SettingsPanel._fmt`'s
   `"%.2e" % v` throws "unsupported format character" on Godot 4.7 for small
   tuning values; non-watertight pool parts emit benign numpy matmul warnings
   during analysis (output props verified NaN-free).
   Streaming battle playback LANDED 2026-07-11 (5/5 PASS + concurrency
   self-test, `sim/score_stream.py`), direct owner request — match/solo runs
   computed their whole ~15k-step trajectory before Godot could render
   anything, a blocking overlay for up to 30-60s at high RPM (the RPM-ceiling
   numbers above). `battle.py`'s `simulate_battle` gained optional trailing
   `stream_path`/`stream_interval_s` kwargs (default `None`/off, byte-identical
   output otherwise — all 14 pre-existing call sites untouched): an NDJSON
   side-channel (`stream_header` once, one `batch` line per flush bounded by
   flush count not step count, a final `done` sentinel) written alongside the
   existing in-memory accumulation, flushed at output-step granularity (never
   inside the contact-gated substep loop). `match.py`/`arc_pipeline.py` thread
   it through for `"match"`/`"solo"` modes only (`"preview"` already
   round-trips in ~0.15s). Godot: `PipelineClient.gd` tails
   `stream_<mode>.jsonl` by byte offset (never re-reading the growing file)
   and emits a new `progress` signal carrying only each poll's delta;
   `Playback.gd` gained `append_steps` (O(new data), not a full reindex) and a
   `live` follow-mode that snaps to the latest sample instead of free-scrub;
   `Main.gd` swaps the busy overlay for an early best-effort battle view once
   ~1s of sim time buffers, then always performs its normal full authoritative
   reload on `pipeline.finished` — correctness never depends on the streamed
   provisional view. A `code-review high` pass caught two real bugs fixed in
   the same landing: `Playback` never reset `_by_body`/`t_end` between runs
   (a second match's live-streamed steps would append after the first
   match's much-later `t_end`, breaking `sample()`'s sorted-time invariant —
   not caught by autopilot smoke since each run only exercises one match per
   process); and returning to the title screen mid-stream left stale
   `_pending_action`/`_live_battle_active` state that could hijack the player
   back into battle once the abandoned pipeline call finished, or
   permanently disable the live view for the rest of the session after one
   mid-stream failure. Also dropped an unnecessary `os.fsync()` per flush
   (a same-machine scratch file only needs `flush()` for cross-process
   visibility; fsync's disk-durability barrier worked against the feature's
   own latency goal). Gate: `docs/streaming-acceptance-criteria.md`.
   Rigid-body physics port LANDED 2026-07-13 (all gates green, 3 subagent
   reviews + a 4th post-fix review, all clean), direct owner request — the
   hand-tuned heuristic (scalar spin + quadratic drag + a sine-wave wobble
   oscillator) is replaced with genuine rigid-body physics: quaternion
   orientation, Euler's equations, the real inertia tensor from geometry
   (`analyze.py`'s `combined_inertia`, previously computed but only its max
   moment ever used). New `sim/rigidbody.py` — a generic quaternion+Euler's-
   equations RK4 integrator, gated standalone (`docs/rigidbody-acceptance-
   criteria.md`) against closed-form physics (torque-free conservation,
   fast-spin precession rate AND direction, quaternion normalization,
   torque-injection ramp) before touching game code. `battle.py`'s solo
   dynamics, two-body collision, and wall-strike were each ported in turn
   (Phase 1a/1b/1c): collisions and wall strikes now apply a genuine
   transverse (off-axis) angular impulse from a 3D lever arm at the contact
   point, so a hit can knock a top's spin axis off-kilter — physically
   impossible under the old model, and the direct mechanism behind
   validating the owner's hypothesis that a tall/heavy COM is stable solo
   but a liability once knocked off-axis in battle (`score_collision.py`
   crit6, `score_wall.py` crit6 — both use a controlled COM-height-scaling
   methodology since raw reference-vs-reference comparisons are confounded
   by absolute mass/inertia). `Body` keeps scalar `lean`/`lean_az`/`spin`
   as permanent, always-synced convenience mirrors of the real
   quaternion/omega state (NOT a temporary shim) since gear-mesh spin-steal
   and wall-scrub legitimately model their effect as direct Z-axis angular-
   momentum adjustments. Deliberately deferred: unifying the bit-tip drive
   channel's translational force with the real contact friction (high risk
   to the most delicately-tuned mechanism in the sim, no live correctness
   gap — `score_solo.py`'s energy-honesty check already verifies the whole
   system via the real tensor) — needle/ball/flat tip differentiation stays
   on the pre-port heuristic for now, a known, documented gap. Performance:
   `rigidbody.py` gained a scalar (non-numpy) rotation-only fast path plus
   a shared-rotation-matrix optimization in `battle.py`'s hot torque
   function — numpy's per-call dispatch overhead dominates at this array
   size, called up to 4x per RK4 substep, tens of thousands of times per
   battle; combined ~5x speedup keeps the live-preview panel's <1s budget
   (`score_builder.py` crit5) intact.

   Playtest bug fix (same day): the owner reported the pre-launch ghost
   showed correct CW/right-spin by default but battle needed "reverse"
   toggled to get CW behavior. Root cause was NOT a Godot rendering bug —
   ghost and real battle playback provably share identical rendering code
   (verified two independent ways) — it was a genuine sign error in
   `_rotational_torque`'s gravity-pivot torque: gravity itself contributes
   zero torque about the COM (it acts there); the real driver is the
   ground's normal reaction force at the offset contact point
   (`F_normal ~= -F_gravity`), so `tau = r_contact x F_normal =
   -(r_contact x Fg)` — the negation had been missing, making tops
   precess OPPOSITE their real gyroscopic sense since the Phase 1a
   landing. Verified via independent analytical derivation + numerical
   check (both confirmed against the standard "a top precesses the same
   rotational way it spins" result) before touching code — this is the
   single most consequential fix in the whole initiative, so it got
   re-derived from scratch rather than pattern-matched. Slipped past
   `score_rigidbody.py`'s precession gate because that check only ever
   compared `abs(rate)` to theory, never direction — fixed alongside (now
   checks both spin polarities' sign too). The fix has real behavioral
   consequences, not just a relabeling: tops now show a genuine "sleeping
   top" settle (lean peaks early, then decays toward a stable low value —
   real, well-documented gyroscopic physics) instead of growing wobble
   toward death, and orbits now settle toward an outer equilibrium instead
   of reliably spiraling inward. Three gate criteria were reframed to match
   (`score_solo.py` crit8, `score_stadium.py` crit3/crit4 — see each file's
   docstring and `docs/stadium-acceptance-criteria.md`'s changelog for the
   full reasoning and self-test redesigns). Also fixed the same playtest
   session: a mislabeled Godot checkbox ("Reverse spin (CW)" had it
   backwards — unchecked/default was already correct CW), and a box-
   stadium corner-trap bug (`wall_probe`'s box-shape branch picked a single
   axis-aligned wall normal via a hard comparison, so a top wedged in a
   corner oscillated between X-only and Y-only micro-strikes every substep
   instead of ever recoiling out along the diagonal — fixed to treat the
   corner as a rounded post with a smoothly-varying diagonal normal, gated
   by a new `score_box_stadium.py` crit7).

   Tip-contact realism (Phase 1 of a 3-phase follow-up initiative) LANDED
   2026-07-13 (7/7 PASS, `sim/score_drive.py`, subagent-reviewed clean),
   direct playtest feedback: "a needle tip bit produces linear-ish motion
   when it should really hold a top in place. Same with ball - they all
   kind of perform the same." `analyze.py` already classified a `tip_type`
   (point/flat/ball/rubber) per bit but it was discarded before reaching
   `battle.py` — only `mu_tip` survived, and point/ball shared the same
   value. `Body` now carries `self.tip_type`; the drive-saturation curve
   gained an exponent (`TIP_SAT_EXP`, new `battle.py`
   `TIP_SAT_MM_BY_TYPE={"point":6.0,"ball":1.0}` per-type offset) — but
   SCOPED to only point/ball (`if b.tip_type in TIP_SAT_MM_BY_TYPE`), after
   discovering live that applying the exponent globally was NOT "barely
   affected" for flat/rubber as first assumed (a real ~34% drive reduction),
   which broke `score_wall.py` crit6 and `score_stadium.py` crit3 until
   scoped. New `score_drive.py` crit7 gates the magnitude (point/flat drive
   ratio <=0.015); its self-test found the two new levers (exponent + per-
   type offset) are SYNERGISTIC, not independently load-bearing — neither
   alone moves the ratio off baseline, so the self-test disables both
   together. Full details/changelog: `docs/drive-acceptance-criteria.md`.

   Vertical DOF / airtime (Phase 2 of the same initiative) LANDED
   2026-07-13 (7/7 PASS, `sim/score_airtime.py`, full regression sweep
   clean, subagent-reviewed clean — the plan's own "architecturally
   riskiest phase" callout), same playtest session: "Are battling tops
   capable of leaving the ground in this sim? ... recoils should
   absolutely cause air time." The sim was strictly 2D-planar before this —
   no z/vz state anywhere. `Body` gains `z` (height LOCAL-RELATIVE to the
   dish surface at the body's x,y — world height = dish_height(r)+z, so
   "grounded" is always z<=0) and `vz`; a new vertical-integration substep
   (ballistic, semi-implicit Euler) runs FIRST in the per-body substep loop
   — before grip and the rotational-torque call — since both need the
   current substep's airborne state. A collision or wall strike with real
   contour slope now launches a body vertically (`K_VKICK`/`K_VKICK_WALL`,
   reusing the SAME contour-slope signal the existing gear-tooth lobe-
   restitution bonus already computes, so a smooth contour kicks ~0 even on
   a hard hit). While airborne: grip forces to 0 (auto-zeroing tip-drive and
   Coulomb friction torque), the dish-slope gravity pull and impulse-
   velocity floor-friction decay both suspend, and — the one REQUIRED
   physics correction, not a tuning choice — the gravity-PIVOT torque in
   `_rotational_torque` suspends too, since it's derived from a ground
   reaction force that doesn't exist mid-flight; a body in free flight shows
   genuine torque-free tumbling, itself correct physics for an asymmetric
   top. Aerodynamic drag torque keeps applying regardless (contact-
   independent). `telemetry.py::mech_energy` gained vertical KE + the `+z`
   PE term atomically with the substep-loop change;
   `score_stadium.py`/`score_solo.py`'s energy-honesty checks gained an
   airborne exemption (a kick is a discrete injection event, same treatment
   as the existing wall-spring exemption). Collision detection stays
   height-agnostic in v1 (a deliberate scope decision — no real 3D
   collision volumes exist in this codebase's geometry model, and a future
   "quake bit hopping into another top" should still register as a hit).
   Godot: `TopBody.gd::pose()` gained an optional `z_rel` param (added to
   the render height); `Playback.gd::sample()` interpolates `z`;
   `Main.gd`'s live-playback pose call passes it through (the setup-time
   ghost call is left on the 0.0 default — never airborne pre-launch).
   `K_LAND_REST`/`V_LAND_STOP_MM_S`/`K_VKICK`/`K_VKICK_WALL` are explicitly
   flagged uncalibrated starting placeholders — `K_VKICK`/`K_VKICK_WALL`
   specifically were raised from an initial guess of 0.15 (13x/40x) after
   measuring live that 0.15 produced flight times shorter than one emitted
   frame (DT=0.02s), i.e. mathematically real but never actually visible.
   Full details/changelog, including two real methodology bugs found and
   fixed while building this gate (a magnitude-of-sum torque comparison
   masked by dominant aero drag; a naive per-step ballistic check broken by
   legitimate mid-flight bounces): `docs/airtime-acceptance-criteria.md`.
   Pushed to origin/main 2026-07-13 per direct owner instruction to
   proceed rather than wait — a real, separate blocker (battle-mode
   preload/timeout, see below) currently prevents live battle playtesting
   on this machine, so the plan's own playtest-checkpoint step couldn't
   happen; magnitudes stay flagged uncalibrated pending that pass whenever
   it becomes possible. One known gate flake unrelated to this phase's
   code: `score_builder.py` crit5 (live-preview budget, <1.0s) measured
   ~1.2s on this machine during this session — confirmed via a git-stash
   A/B test that the identical Phase-1-only committed baseline is equally
   slow (~1.22s vs Phase 2's ~1.24s, a ~1.6% difference), so this traces to
   environmental machine load on a very long session, not a Phase 2
   regression; needs a quiet-machine re-check.

   Separately, the owner reported (2026-07-13) that BATTLE mode (not solo,
   which works) takes close to a minute+ to preload before playout starts,
   and hit a "pipeline timed out" error before a battle finished rendering
   — confirmed pre-existing (a git-stash A/B test on the SAME preview
   scenario showed the pre-Phase-1 committed baseline was equally slow),
   so not caused by this session's tip-drive/airtime/quake work. Needs its
   own dedicated investigation in a future session — likely candidates:
   `battle.py`'s spin-gated substep refinement (`frame_n_sub`, fires on
   spin magnitude ALONE, unlike the contact gate, so even solo/preview runs
   at moderate-to-high rpm multiply substep count significantly) or the
   streaming-battle-playback pipeline's own timeout configuration. Not
   chased further this session per direct owner instruction to move on
   and close out rather than open a new investigation.

   Quake bit (Phase 3, the final phase of this initiative) LANDED
   2026-07-13 (6/6 PASS, `sim/score_quake.py`, full regression sweep
   clean including the 3-gate umbrella, subagent-reviewed clean), same
   playtest session: "the 'quake' bit is specifically designed to induce
   jumping and erratic behavior (which I see in the animation, but not in
   the physics)." The quake bit had zero representation anywhere in the
   codebase before this — no keyword classification, no mechanism. Unlike
   Phase 2's collision/wall vertical kicks (impulse-triggered off a real
   contact event), quake is SELF-triggered: a deterministic pseudo-random
   per-frame check (`battle.py`'s `_quake_phase`, `hashlib`-salted per
   body, NOT a stateful RNG — replay determinism falls out for free),
   computed ONCE per emitted frame (never per-substep, since a frame's
   substep count varies with spin/contact state) and applied BEFORE that
   frame's emission so the kicked state is what actually gets recorded.
   A trigger launches the body vertically (reusing Phase 2's vertical-DOF
   substrate exactly) plus a smaller, independently-salted "stumble" in a
   deterministic-pseudo-random direction, both funded from spin (a
   per-event drain cap, `QUAKE_DRAIN_CAP_FRAC`, is a battle.py MODULE-level
   constant specifically so it's monkey-patchable for gate self-tests).
   `analyze.py` gained quake keyword classification (pending verification
   against real community naming, not a blocker per its own docstring).
   Deliberate scope deviation from the original plan: this phase does NOT
   modify `score_drive.py`'s existing `crit3_energy_ledger` to "widen" it
   for quake — that check is deliberately narrow-scoped and already gated;
   `score_quake.py` has its own independently-scoped energy-honesty
   criterion instead, following the same shape without risking the
   existing formula. Three real design bugs were found and fixed WHILE
   building this gate (not pre-existing, discovered live): (1) an
   erraticness self-test comparing quake-tip vs flat-tip heading variance
   averaged over a whole run diluted to near-nothing (quake only fires
   ~3% of frames); a second attempt (variance in near-vs-far-from-event
   windows) actually INVERTED because ordinary steady orbital turning
   has large but consistent heading change that isn't "erratic" in any
   meaningful sense — landed on a direct per-event before/after deflection
   measurement instead; (2) an energy-honesty check that compared observed
   spin payment against a formula reading its OWN gain from the same
   trajectory's metadata, so disabling the gain also zeroed the "expected"
   value together — a genuinely broken drain path and an honestly-
   configured zero-cost hop were indistinguishable; replaced with a
   proportionality check (2x the gain should ~2x the payment) with a self-
   test that clamps the drain CAP instead; (3) that same check also needed
   to subtract ambient aerodynamic drag (which decays spin every frame
   regardless of quake, and at typical battle spin is roughly an order of
   magnitude larger than the quake-specific payment) using the same
   aero-only baseline formula `score_drive.py`'s crit5 already uses — full
   details in `docs/quake-acceptance-criteria.md`'s changelog section.
   `K_QUAKE_RATE`/`K_QUAKE_HOP`/`K_QUAKE_DRAIN` are uncalibrated starting
   placeholders, same convention as Phase 2's constants. Pushed to
   origin/main same day, closing out this 3-phase initiative for the
   session per direct owner instruction to move on rather than wait for a
   live playtest (currently blocked by the battle-mode preload/timeout
   issue noted above).

   Unified tip-contact model, Phase A LANDED 2026-07-19 (7/7 PASS + 4
   severed-mechanism self-tests, `sim/score_tipcontact.py`), direct owner
   request to rebuild tip physics "ground up from first principles" instead
   of an elaborate calibration rig: `sim/tipcontact.py` is a standalone
   model — ONE regularized Coulomb law at a geometrically exact contact
   point, applied to BOTH COM translation and rotation — the eventual
   replacement for battle.py's split model (slip friction consumed as
   torque-only + the hand-tuned drive channel; battle.py's slip also omits
   `v_com`, so a sliding non-spinning body never brakes). Landed exactly
   like `rigidbody.py` was: gated in complete isolation against closed-form
   physics (sphere spin-release `v_f=(2/7)w0*R` and slide-no-spin
   `(5/7)v0`, both magnitude AND direction; the owner's tilt-sweep
   experiment verbatim — `v_f(theta)=(2/7)w0*R*sin(theta)` is EXACT for a
   uniform sphere; drilling-ramp `(2/3)mu*m*g*r_flat/I3`; precession rate
   both spin polarities) before any game code is touched — zero game-code
   changes in this landing, so no behavior shift yet. Tip surface = facet
   of radius r_flat truncating a sphere of radius r_curv (exactly what
   `analyze.py::tip_metrics` measures); a uniform sphere is the degenerate
   case, so the sphere ladder validates the exact code path ball tips use.
   Two findings Phase B must absorb: the exact lowest-point solve gives
   contact offset `max(r_flat, r_curv*sin(theta))` where battle.py's
   heuristic uses `min(...)` (a different surface — leaned flat tips gain a
   real rim lever arm, `LEAN_0_RAD`'s +0.05 floor becomes unnecessary), and
   the effective precession pivot is the tip's center of curvature
   (`r_eff = com_h - r_curv*cos(alpha_f)`, 25-33% off the naive `com_h`
   lever at game scales). Shape differentiation now EMERGES at identical
   friction: needle/ball/flat path-length separate 3.3x/2.4x and the flat
   drains spin 60-200x faster than rounded tips, from geometry alone —
   needle-vs-ball spin-life ordering is deliberately NOT gated (both run
   near-rolling with sub-1% parameter-delicate drains; see the acceptance
   doc). `sim/tipcontact_lab.py` (tilt-sweep/shapes/single -> JSON+PNG in
   gitignored `runtime/tipcontact/`) is the owner-facing version of the
   experiment ladder. Gate: `docs/tipcontact-acceptance-criteria.md`.

   Phase B — the swap — LANDED 2026-07-19 same session (4 commits, all 16
   gates green, headless autopilot smoke OK): battle.py's drive channel
   (K_TIP_DRIVE saturation curves, TIP_SAT_* per-type constants, bite,
   outward bias, rolling-ceiling clamp) is RETIRED — the same Coulomb
   force whose torque the RK4 rotation applies now feeds COM translation,
   with slip = total v_com + omega x r_c at the exact contact point,
   drilling friction, and an impulse-limited stability clamp
   (`_contact_torque_force`, a parity-gated scalar port: score_tipcontact
   crit8, 1e-15). Two model corrections were forced by measurement DURING
   the swap and re-gated in tipcontact.py first (crit9): (1)
   Contensou-coupled spin/slide friction — pure point-Coulomb captured
   every top into the Euler-disk rolling-in-place attractor (slip pinned
   at ~LAMBDA, force whirling at ~163 rad/s, tops parked at ~5mm/s); a
   spinning patch is LUBRICATED laterally, Pade forms pinned to the exact
   patch integral (quadrature in-gate, KAPPA_TAU=2.15 fitted); (2)
   flush-facet patch — the patch only exists within the elastic flush
   angle (THETA_FLUSH=0.03 rad); past it the contact is the bare rim
   point with full Coulomb grip (the flat tip's wheel drive — tapering
   the patch over the whole facet half-angle wrongly lubricated the
   leaned rim and killed flat self-drive). Other landings in the swap:
   dish gravity merged into the SAME grounded channel as friction (the
   split measurably produced an 80-vs-80mm/s opposing standoff that
   parked every top); collision impulse reads TOTAL closing velocity
   (grounded travel is real momentum; writes still go to vx_imp);
   telemetry.mech_energy gained the lean-PE term via new com_h_mm
   metadata (lean now swings widely — righting previously read as a
   false 13%/step energy rise) and PARK_SPEED_DEFAULT moved 30->8mm/s;
   TIP_R_CURV default 25->8 (under the exact solve, curvature center
   above the COM is literally a tippe-top — the old default made every
   unknown-bit body flip itself; real physics, wrong default); a
   pre-existing `props.get(...) or default` bug swallowed legitimate 0.0
   tip fields (caught by the parity gate); K_IMP_DAMP 0.5->0.1 (Coulomb
   slip now brakes knockback physically). Tuning surface: 8 drive dials
   deleted, new MU_TIP_SCALE (global floor-friction multiplier — the
   "flat tips should travel" lever, measured 1.7x travel at 0.5) and
   A_PATCH_MAX_MM (elastic spinning-patch cap) added; GLIDE_CONFIG
   re-based. Gate re-anchors, each with measured bases in docstrings +
   doc changelogs: score_drive rewritten (Coulomb-cone bound replaces the
   alpha_tip_coeff ledger; friction-braking scenario replaces the
   ceiling check; point-anchoring 0.35 speed + 2x life, geometry-swap
   self-test), score_stadium (early-life circling window; grip-binding
   criterion replaces the collapsed lean-gap observable), score_solo
   crit8 (settle = point-tip archetype; flat tips now genuinely ride
   their rim till death — the real behavior), wall/airtime/box launch
   speeds (650->740, 150->350). GAME FEEL CHANGES BY DESIGN: tip
   archetypes emerge from geometry at identical mu (point anchors ~110s;
   flat wanders and dies at ~34-51s by topple, riding lean ~0.35; THE
   FIST wanders ~19mm/s for 91-95s), solo tops settle into pocket wander
   instead of pumped circling, knockbacks glide. Needs an owner playtest
   verdict; every lever is on the tuning panel. alpha_tip_coeff emits 0.0
   for one release (tip_drain_max replaces it). Phase C (video/SwitchPro
   calibration — now fitting ~3 physical numbers: MU_TIP_SCALE,
   A_PATCH_MAX_MM, K_DRAG_RESID) is future work, stacked on this model.

   Spin-decay/recoil remediation, Phase A step 1 LANDED 2026-08-05 (11/11
   PASS, `sim/score_tipcontact.py`), following the measured diagnosis in
   `docs/handoffs/2026-08-04-spin-decay-and-recoil-diagnosis.md`. **A fresh
   session continuing this work should read
   `docs/handoffs/2026-08-05-phase-a-landed-and-next-steps.md` FIRST** — it
   carries the owner's standing mandate to drive straight through the
   remaining steps without pausing for sign-off, corrects two of the
   predecessor doc's conclusions, and records two falsified hypotheses so
   they are not re-derived. Core finding: every force in the tip model
   dissipates through SLIP, so all of them go silent at rolling — a top
   riding its tip's rim finds that state and coasts (measured: contact slip
   collapsing 3118 -> 2.8 mm/s; with aero disabled spin parks at 6300 rpm
   draining -0.1 rpm/s indefinitely). `K_DRAG_RESID` at 8.5x the Unit-1
   constant was not compensating for a weakened drain, it was substituting
   for one that goes to exactly zero, which is why bit choice was inert and
   the decay curve had the wrong shape. The rigid flush-facet patch
   (`THETA_FLUSH` = 1.72 deg) is zero at every lean a real settled top holds
   (measured 20.9 deg PagodaCalm, 5.3 deg THE FIST), disabling the drilling
   drain AND the Contensou coupling together. `tipcontact.py` gained
   `traverse_torque` (rolling/hysteresis resistance: the contact sweeps
   around the tip's contact circle, constant-magnitude torque -> LINEAR
   spin-down, contact-offset lever makes bit choice load-bearing) and a
   compliant-rim `d_rim` branch of `patch_radius` (annular crescent past
   flush instead of a zero-area rim point; flush angle becomes derived
   rather than a magic constant). Both are STRICTLY default-off —
   `c_roll=0.0`/`d_rim=0.0` reproduce the previous model bit-for-bit, so
   criteria 1-9 including the battle.py scalar-port parity check pass
   unchanged and NO game code was touched. Measured at `c_roll=0.085`: spin
   life 75-109s against an owner-confirmed real target of ~77s, constant-rate
   backbone (half/half rate ratio 1.000), needle/flat spread 11-20x.
   Critically, the owner's playtest testimony (mem.db
   `research/arc-flat-bit-real-behaviour`) establishes that **rim contact is
   CORRECT** — a real flat bit does NOT sit flush and sleep; it rides its rim
   (the concave stadium slope plus a gyroscopically upright top puts the
   contact on the circle's EDGE, which drives it around the stadium like a
   wheel) and jitters like a spinning coin even on flat ground. Do not "fix"
   this by making tops sleep flush — that was a wrong turn during this
   session that produced the right number by the wrong mechanism. Known gap,
   deliberately not closed in a tipcontact-only landing: the decay curve is
   steep-then-gentle where real decay is gentle-then-steeper-then-gentle (the
   gentle start is high-rpm "burnout" = Contensou), which needs near-flush
   contact and therefore the slope-relative contact frame — lean is still
   measured against WORLD vertical rather than the local dish normal, the
   long-documented flat-Earth contact approximation, and that is battle.py
   work (next step).

   Spin-decay/recoil remediation, step 2+3 LANDED 2026-08-05 (all 17 gates
   green; `score_tipcontact.py` now 12/12 + 6 self-tests). **A fresh session
   continuing this work should read
   `docs/handoffs/2026-08-05-slope-contact-frame-measurements.md` FIRST** — it
   records why the initiative's core fix ships DISABLED, three falsified
   fixes, and the one decision that unblocks steps 4-5. Summary: the
   slope-relative contact frame (`battle.surface_normal`, the long-documented
   "flat-Earth contact approximation") is implemented and correct — with it
   on, an upright top on the dish slope reads as riding the EDGE of its tip
   circle (the owner's playtest description), the 2026-08-04 settle-and-coast
   pathology disappears, and the rim lever alone gives a healthy -156 rpm/s
   Coulomb drain. But rim contact makes the tip a WHEEL whose rolling ceiling
   is `a_c*omega` = 3.6 m/s at 8000 rpm for PagodaCalm's measured 4.34mm
   facet, against a bowl that can hold at most `sqrt(g*sin*cos*r)` = 0.79 m/s
   (and `sin*cos <= 0.5` caps that for ANY slope), so every launch rings out.
   It therefore ships behind `SLOPE_CONTACT_FRAME = 0`; with the flag off the
   engine is byte-identical to the previous model (verified by trajectory
   hash, bowl/box x solo/two-body). Steps 4 (gate re-anchor) and 5 (recoil
   refit) are deliberately NOT started — re-anchoring against a model that
   rings every launch out would bake the pathology into the gates, exactly
   the mistake the predecessor doc warns about. Also landed, all default-off
   and parity-gated at all four `(c_roll, d_rim)` corners: `battle.py` scalar
   ports of `traverse_torque` and the compliant-rim `d_rim` patch branch,
   plus `C_ROLL`/`D_RIM_MM` on the tuning surface (47 dials). One genuinely
   NEW mechanism, `tipcontact.traverse_force` (crit12 + self-test S6): Phase A
   charged rolling hysteresis only for the contact sweeping around the TIP,
   but it also sweeps across the FLOOR as the body translates, and charging
   one half without the other is what leaves the rim wheel-drive unopposed —
   `F = -c_roll*N*v/sqrt(|v|^2 + V_ROLL_REG^2)`, same coefficient, no second
   dial. Consistency win worth keeping: the `c_roll = 0.085` Phase A measured
   from SPIN LIFE (owner target ~77s) independently predicts travel speed
   `0.22*a_c*omega` ~ 800 mm/s at 8000 rpm, the real-world scale for a wide
   flat bit. Criterion 10's rate measurement had to sever the new
   translational half to stay isolated (leaving it on doubled the apparent
   rate, -21.5 vs -10.3 rad/s^2) — the confound its own docstring predicted.

   Owner review of that landing (same day) confirmed the PHYSICS and
   redirected the work: ringing out IS correct for a flat bit — "that bowl
   design is too small to contain battling tops running at 8,000 RPM (ball
   and needle would be fine) but flat would absolutely run around the bowl
   and climb out". Measured and confirmed: with the frame on, tip archetype
   decides containment (needle stays in 3k-20k rpm; ball stays in at 3k/8k
   and rings out at 14k/20k; flat rings out at every rpm), and `K_WALL = 30`
   is separately a leftover from the pre-frame speed scale (holds ~250 mm/s
   against tops now orbiting at 800-930). Owner spin-life testing gives
   20-45s on a well-balanced combo, so the sim's 27.5s driving flat bit is
   in range and `c_roll = 0.085` stands (the earlier ~77s figure is not the
   comparison for a top that is actually running).
   The owner also set a new acceptance measure — the **flower pattern**: an
   attack bit like a flat should "rise up from the bowl and descend again in
   a sort of triquetra/trinity knot-like shape", and if it doesn't,
   something is up. Implemented as `telemetry.rosette()` (apoapsis detection
   -> petal count / azimuth advance / apoapsis-periapsis excursion, plus a
   FLOWER / no-flower verdict in the telemetry report). **It does not
   appear**: excursion measures 1.005 with the frame on and 1.022 with it
   off — the radius varies by under 1%. Sweeping 18 stadium geometries
   (R_BOWL 100-320, wall slope 0.5-1.2, profile exp 1.5/2.5, apron 0.05-0.20,
   apron width 80/140mm) never exceeds 1.04, so a bigger stadium alone does
   NOT produce it. All of it traces to one gap: the spin axis never tilts
   onto the local surface (measured lean 1-4 deg against a slope-relative
   lean of 20-40 deg), so the contact azimuth stays pinned downhill and the
   drive is a constant tangential push instead of a direction that rotates
   with the top's own precession — which is what should draw the petals. The
   alignment torque exists (friction's radial component, ~1.5 deg/s at 8000
   rpm) but the top leaves the bowl in under 4s. **Spin-axis alignment to the
   local surface normal is therefore the next piece of work, and the flower
   is a directly measurable pass/fail for it.** Also landed: `R_WALL_MM`
   (defaults to `R_BOWL_MM`, strict no-op) splitting the stadium into centre
   dish / gentle apron / boundary wall so `wall_probe`'s spring and strike
   physics stop firing across the whole apron — plumbing for the enlarged
   stadium, whose geometry is deliberately NOT changed yet.

   Phase 1 of the roadmap that followed (normal force + spin-axis alignment)
   LANDED 2026-08-05 (7/7 PASS + 3 self-tests, `sim/score_alignment.py`).
   **A fresh session should read
   `docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md` FIRST** —
   it falsifies two claims made just above and replaces them with measured
   mechanisms. What landed: the contact normal force is now derived from the
   SURFACE CONSTRAINT rather than assumed quasi-static
   (`battle.surface_load_factor` + `dish_curvature`). A grounded COM is slaved
   to `dish_height(r)`, so `N = m*(a.n_hat + g*n_z)`; substituting the
   constraint, the in-plane radial acceleration CANCELS EXACTLY, leaving
   `load = 1 + (z''*rdot^2 + z'*v_phi^2/r)/g` — a function of position and
   velocity only, which is what makes it well-posed rather than circular (N
   feeds friction; if it depended on friction every substep would need an
   implicit solve). Load factor measures up to 2.84 on a fast orbit, <=1.21
   everywhere in the shipping stadium. Also landed: the LAUNCH ATTITUDE DOF
   (`lean_deg`/`lean_az_deg` on any launch entry — before this `Body` seeded
   `q = identity` unconditionally and every top launched perfectly upright,
   the single most behaviour-defining launch DOF simply absent); passed
   through verbatim by match.py/arc_pipeline.py, exposed in Godot as a
   "Launch tilt (deg)" slider with the setup ghost standing at its launch
   attitude. **Two falsifications, both gated:** (1) `K_SURF_TILT = 0.95`
   asserted the spin axis tracks 0.95x the local surface tilt; measured on a
   constant-slope cone bench the real ratio is `theta/beta ~ h*N/(I3*w*
   Omega_orbit)` = **0.0194 at 8000 rpm**, i.e. the assertion overstates it
   **49x**, and it HALVES for every doubling of spin (measured 2.15, 2.06).
   Load transfer moves it 25% where ~6000% would be needed. A top at battle
   rpm on a bank genuinely stays world-vertical — correct physics, so
   `contact_tilt_factor` is retired rather than retuned. (A clean bonus check
   kept as crit3: settled lean is EXACTLY proportional to N — lean(LT=1)/
   lean(LT=0) = 1.238-1.253 against a load factor of 1.2000.) (2) The flower
   is NOT blocked on alignment. With the in-plane force budget cleared the
   dish ALREADY draws a 2.32-petal rosette at excursion 1.42, and the petal
   count is the apsidal ratio its own potential predicts,
   `sqrt(3 + BOWL_PROFILE_EXP)` = 2.35, invariant to the launch (the launch
   sets the excursion, the dish sets the petals). What erases it is the
   IN-PLANE FORCE BUDGET: traverse resistance at `C_ROLL = 0.085` is a
   Coulomb brake of 833 mm/s^2 — 61% of the dish's entire restoring
   acceleration at mid-radius — and alone collapses excursion 1.209 -> 1.000;
   the rim wheel drive (mu*N ~ 1300-2000 mm/s^2) then pumps the orbit
   monotonically to the boundary. The predecessor's "18 stadium geometries
   never exceed 1.04" was measuring the drive, not the dish. Corollary worth
   having before Phase 2 resizes anything: the drive ceiling `a_c*omega` =
   3.64 m/s at 8000 rpm needs a 1.9 m stadium to contain, so it is a
   drive-model problem (rattle / mu / sustained direction), not a stadium-size
   one. Everything ships DEFAULT-OFF (`LOAD_TRANSFER = 0`, byte-identical at
   defaults), same staging as `SLOPE_CONTACT_FRAME`/`C_ROLL`/`D_RIM_MM`; the
   flip was measured against the full suite and costs four root re-anchors
   (`score_stadium` crit3 — which gates the deliberately-retired K_SURF_TILT
   and must be REPLACED, not retuned; `score_wall` crit6; `score_drive` crit7;
   `score_quake` crit4) plus three umbrella cascades. Recommendation in the
   handoff: flip all four staged flags together, once, rather than four times.
   Gate: `docs/alignment-acceptance-criteria.md`.

   Phase 2 of that roadmap ("Stadium as geometry, not a spring") LANDED
   2026-08-05 (7/7 PASS + 4 self-tests, `sim/score_stadium_geometry.py`).
   **A fresh session should read
   `docs/handoffs/2026-08-05-phase-2-stadium-as-geometry.md` FIRST** — it
   falsifies a number that routed the whole initiative. Core finding: the
   surface constraint was only half implemented. `battle.py` integrates
   position in the flat horizontal plane, so everything the stadium does to
   in-plane motion must arrive as an in-plane acceleration, and step 2c
   supplied exactly one term — gravity's along-slope pull, `a_r =
   -g*z'/(1+z'^2)`. That is the right FORCE, but a constraint is not only a
   force: the Lagrangian for a particle on `z = h(r)` gives `rddot =
   [v_phi^2/r - g*h' - h'*h''*rdot^2]/(1+h'^2)`, so TWO terms were missing,
   both constraint effects — the `(1+h'^2)` effective mass on radial motion
   (a body climbing a steep wall is mostly moving VERTICALLY; its horizontal
   coordinate barely advances) and the wall-curvature choke `-h'h''rdot^2`.
   Both vanish identically at `h' = 0` and are ~20% on the shallow centre
   dish; on a steep wall they decide everything. **Consequence, and the
   falsification:** the circular-orbit balance becomes `v^2/r = g*tan(beta)`
   — the textbook BANKED TURN, unbounded — where the old model gave
   `g*sin(b)cos(b)`, whose `g/2` ceiling over all slopes is the "no dish
   geometry can hold 3.6 m/s under 1.9 m across, so it is a drive-model
   problem not a stadium one" conclusion in BOTH predecessor handoffs. That
   cap is an artefact of the dropped factor, and the old model is not merely
   low but NON-MONOTONE: measured at r=175 in a 200mm arena, it peaks at 964
   mm/s near 45deg then FALLS to 561 at 84deg, while the exact constraint
   climbs 907 -> 1829 -> 2843 -> 4006 mm/s. The tip drive's own rolling
   ceiling (`a_c*omega` = 3639 mm/s at 8000 rpm) is therefore containable by
   geometry, in an arena the game already has. Independent cross-check kept
   as crit3: Phase 1's `surface_load_factor`, derived the day before from a
   different equation, returns `load = 1 + z'^2` on the banked orbit, i.e.
   `N = m*g/cos(beta)` — the textbook banked-turn normal force, matched to
   1.4e-16, neither formula fitted to the other. Also landed: the stadium
   surface is now THREE zones in one function (`dish_slope`/`dish_height`/
   `dish_curvature` — centre dish / apron / boundary wall band, with
   `WALL_RIM_SLOPE` + `WALL_PROFILE_EXP` ramping the band), so ring-out is
   emergent overshoot — with `K_WALL = 0`, no spring anywhere, the measured
   escape threshold is the closed-form energy budget
   `sqrt(2*g*dh/(1+h'^2))` to 0.4%; `Arena.gd::bowl_height` is now a
   term-for-term port of it (fixing a real pre-existing divergence: it
   clamped r to `R_BOWL` and drew a flat strip regardless of
   `WALL_LEDGE_SLOPE`, so the drawn and simulated surfaces disagreed for any
   sloped-apron config); and `frame_n_sub` gained a third substep gate
   (`SURF_CURV_MAX_PER_SUB`, blocklisted from tuning) because the exact
   constraint terms are VELOCITY-dependent and so, unlike the old
   position-only pull, are not integrated symplectically — measured 14.2%
   energy LOSS per 4s on an 83deg wall band at the spin gate's own substep,
   2.1% with the gate, and zero cost on the shipping stadium where the spin
   gate is already binding. Everything ships DEFAULT-OFF
   (`SURFACE_CONSTRAINT = 0`, `WALL_RIM_SLOPE == WALL_LEDGE_SLOPE`), same
   staging as the other four flags, and crit6 gates that as bit-identity
   against an inline re-implementation of the pre-Phase-2 surface rather
   than as approximate agreement. Deliberately NOT done, both blocked on
   evidence the roadmap itself asked for: the stadium is not RESIZED (needs
   real bowl/apron/overall dimensions — the shipped geometry is a deliberate
   2026-07-06 owner decision, and picking numbers without measurements would
   be inventing a stadium), and the return rail is not built (needs to know
   whether it purely redirects or genuinely accelerates). Gate:
   `docs/stadium-geometry-acceptance-criteria.md`. Measured with ALL FIVE
   staged flags on and a wall band at shipping scale (`R_OUT` 210), the flat
   bit's death changes from `ring_out` at 3.3s to `sleep_out` at 19.5s with a
   12.8m path riding r=204 — a top that runs the stadium for its whole life
   and dies of spin rather than geometry, inside the owner's own 20-45s
   spin-life band, and the first time this initiative has produced that.
   Three things it does NOT fix, all load-bearing for the flip decision:
   (1) needle and ball STILL PARK in the pocket (0.1m of travel in 60s,
   never leaving the launch speed) — the pocket-park bistability of the
   slope-contact-frame handoff §3, which lives in the CENTRE of the dish and
   is now the biggest single obstacle to flipping the set; (2) a bigger
   stadium is WORSE (an `R_OUT` 280 / `R_BOWL` 200 / slope-0.6 arena rings
   out at 5.0s where the 210 one holds 19.5s — zone sizing has interior
   optima, it is not a "make it bigger" knob); (3) the flower is unchanged
   and Phase 1's diagnosis survives intact — dish alone draws excursion
   3.313 over 22 apoapses, the full in-plane force budget flattens it to
   1.000.

   Phase P — pocket park diagnosed and broken + the return rail — LANDED
   2026-08-06 (7/7 PASS + 2 self-tests, `sim/score_pocket.py`). **A fresh
   session should read `docs/physics-roadmap.md` (amended in place) then
   `docs/handoffs/2026-08-06-phase-p-pocket-park-and-rail.md`.** The
   roadmap's Phase P blocker measured to its mechanism: the park state is a
   ZERO-SLIP ROLLING CONE (Euler-disk family — slip collapses to 2-3 mm/s at
   thousands of rpm, the lean azimuth whirls at a rate ∝ spin, every Coulomb
   term silent at rolling, the drive whirls with the cone and nets zero —
   real persistent physics, NOT an integration artefact), finished off by
   the floor-side traverse brake charging translation at the tip-side
   coefficient (0.085 → an 833 mm/s² Coulomb brake killing every orbit in
   ~0.5 s). Two mechanisms landed, both default-off in the staged-flag
   ledger: `C_ROLL_T` (params.py, −1.0 = legacy-exact; staged 0.005 —
   ordinary hard-plastic rolling resistance; tipcontact.py mirrored, all 12
   tipcontact criteria + parity green) and the RETURN RAIL (roadmap 2c,
   unblocked the same day by the `arc_designer/docs` patent/terminology
   research pass which answered §6.2: the rail is a toothed rack meshing
   perimeter gear teeth every bit carries, and it genuinely ACCELERATES).
   Rail model: rack-and-pinion no-slip constraint `g = v_t + rho*w3` relaxed
   by a capped tangential force with exact spin reaction `tau3 = F_t*rho` —
   dissipative by construction, dead-beat capped, engagement ramped;
   `RAIL_R_MM = 0` (default) = bit-identical off; `battle.RAIL_SPIN_COUPLE`
   is the self-test severing hook (K_TIP_COUPLE precedent). Measured at 8000
   rpm in the reference stadium (WALL_RIM_SLOPE 12): ball goes from
   0.83 parked-while-spinning to a 27 m rail ride dying honest sleep_out at
   22.4 s with zero parked frames; flat 19 m / topple 20.5 s; needle
   bit-identical rail on/off (never reaches the band) and correctly ANCHORS
   the centre — the centre-pocket park is real stamina behaviour, do not
   "fix" it. With `C_ROLL_T` alone (no rail) the flat's rpm response is
   monotone-then-plateau (1.6/14.8 m at 3k/8k, gated ≥3x). Falsified and
   graveyarded (roadmap §7.5): locus-sweep traverse force, and Rayleigh
   cone-damping torques (the generalized force amplifies transverse torque
   by the unbounded contact Jacobian — destabilizes low-rpm flat even
   capped). THE NEW BLOCKER, measured and traced: AIRBORNE BODIES IGNORE THE
   WALL — a fast body off the wall-band crest goes ballistic (z ≈ +130 mm)
   and crosses R_OUT mid-air where out-of-bounds is height-agnostic; this
   ejects every rail dash above ~8000 rpm, made the quake-hop/rattle
   experiment untestable in the reference stadium, and caps any energetic
   mechanism. Phase 4 is promoted to the blocker with airborne-vs-wall
   interaction as its FIRST deliverable, before the rattle. Gate:
   `docs/pocket-acceptance-criteria.md`. Deliberately not done: tuning-panel
   exposure of `C_ROLL_T`/`RAIL_*` (curated catalog, separately gated —
   cheap follow-up).

   **The living roadmap for this initiative is `docs/physics-roadmap.md`** —
   current state, the next blocker, the staged-flag ledger, outstanding
   owner-evidence requests, and a falsification graveyard of beliefs already
   measured false (do not re-derive them). Read it before starting physics
   work, and AMEND IT IN PLACE when a phase lands rather than only writing a
   new handoff.

   Keep pushing per `docs/playable-state-scope.md`; anything on that doc's
   out-of-scope list needs a human check-in first.

---

## Physics model (Unit 1 target)

Simplified precession model — no full gyroscopic tensor. Makes it feel real without
true physics integration.

State: `(x, y, spin, lean_angle, lean_az, wobble_phase)`

Rules:

- `dspin/dt = -k_drag * spin^2` (quadratic drag; spin in rad/s)
- Drift velocity: `v += k_prec * lean_angle * spin * perp(lean_az) * dt`
- Bowl wall restoring force when `r > R_bowl`
- Wobble grows as spin falls: `lean_amplitude = lean_0 + k_wobble * max(0, 1 - spin/spin_0)^2`
- Topple when `spin < spin_topple`

Tunable parameters (the search space for the agentic loop):

- `k_drag` — spin decay coefficient (range: 1e-6 to 1e-3)
- `k_prec` — lean-to-velocity scaling / precession sensitivity (range: 1e-4 to 0.1)
- `k_wobble` — wobble growth rate (range: 0.05 to 2.0 radians)
- `spin_topple` — death threshold in rad/s (range: 1.0 to 20.0 rad/s)

---

## Feels-real checklist (the five automated gate criteria)

Scored by `sim/score.py` from `trajectory.json`. All five must pass.

1. **Orbits/drifts** - top moves; doesn't sit still
2. **Spin decays realistically** - neither instant nor eternal (10s < T_half < 90s)
3. **Topples convincingly** - wobble grows before death; lean > 20° in final 2s
4. **I_spin response** - higher I_spin top has tighter orbit (smaller mean radius)
5. **COM height stability** - higher COM ratio topples sooner

---

## Repo layout (after Units 1-4 + match app)

```
sim/
  analyze.py       # STL folder(s) -> mass/I_spin/COM/r(theta)/tip contact geometry + assembly validation
  precompute.py    # STL folder -> props.json (+ --glb render-mesh export)
  simulate.py      # single top: props.json -> trajectory.json (Unit 1, untouched)
  rigidbody.py     # generic quaternion+Euler's-equations RK4 rotational integrator
                   #  (+ scalar rotation-only fast path); battle.py's rotational core
  tipcontact.py    # unified tip-contact model: exact facet+cap contact solve,
                   #  ONE Coulomb law -> COM force AND torque, Contensou-coupled
                   #  spin/slide lubrication + flush-facet patch + drilling;
                   #  battle.py's _contact_torque_force is its parity-gated
                   #  scalar port (live since Phase B, 2026-07-19)
  tipcontact_lab.py# owner-facing experiment CLI (tilt-sweep/shapes/single) ->
                   #  JSON+PNG plots in gitignored runtime/tipcontact/
  battle.py        # multi-body segments: contour collision, spin-steal, vertical
                   #  (airtime) DOF (schema v2)
  match.py         # BYO loader + launch-log runner + win-condition decider
                   #  (+ decide_solo_result: one-body terminal state, no decider)
  stats.py         # props -> derived stat panel (documented STAT_DEFS formulas)
  combo.py         # mix-and-match: corpus part catalog + combo folder builder
  builder.py       # visual-builder catalog (alphabetical layers + PNG thumbs) + seeded CPU pick
  render_card.py   # analysis card: part-or-combo -> 5:7 PNG (mass heatmap, stat
                   #  bars, approximate type badge) — visual extension of stats.py
  arc_pipeline.py  # the Godot<->Collider contract (setup/preview/solo/match/catalog/build/cpu_pick/card)
  score.py             # Unit 1 gate   (5 criteria + zombie self-test)
  score_collision.py   # Unit 2 gate   (5 criteria + teleport/free-energy self-tests)
  score_match.py       # Unit 3 gate   (5 criteria + never-triggers/simultaneous/bundled-default)
  score_stats.py       # Unit 4 gate   (4 criteria + degenerate/identical-input self-tests)
  score_drive.py       # bit-tip drive gate (7 criteria + parked/free-energy/ceiling/
                       #  drive-off/swap/disabled-mechanism self-tests; criterion 6
                       #  umbrellas the four Unit gates)
  score_wall.py        # wall recoil gate (6 criteria + energy-gain/pinned-slide self-tests)
  score_stadium.py     # stadium physics gate (6 criteria + pinned/free-energy/
                       #  flat-dish/no-tilt self-tests; telemetry-backed)
  score_builder.py     # builder+CPU gate (6 criteria + detector self-tests;
                       #  hermetic — runs on a generated synthetic corpus)
  score_solo.py        # solo sim mode gate (10 criteria: round-trip/terminal-state/
                       #  physics-parity/no-regression/telemetry + 5 rigid-body-
                       #  engine physics self-tests)
  score_box_stadium.py # box stadium gate (7 criteria: flat-floor/recoil-both-axes/
                       #  ring-out/no-op/bowl-regression/match-guard/corner-normal
                       #  self-tests)
  score_card.py        # analysis card gate (5+1b criteria + detector self-tests;
                       #  hermetic synthetic archetypes, Tier-0 refs when present)
  score_rigidbody.py   # rigid-body engine gate (4 criteria: torque-free conservation/
                       #  fast-spin precession direction+rate/quaternion normalization/
                       #  torque-injection ramp — gates rigidbody.py standalone)
  score_stadium_geometry.py # stadium-as-geometry gate (7 criteria: engine vs an
                       #  independent Lagrangian integrator, banked-turn balance,
                       #  N = m*g/cos(beta) cross-check against Phase 1, the
                       #  falsified g/2 containment ceiling, emergent ring-out vs
                       #  the closed-form energy budget, bit-identical default,
                       #  no-regression + 4 severed-mechanism self-tests)
  score_alignment.py   # normal-force/alignment gate (7 criteria: constraint-derived
                       #  N vs a numerically differentiated COM path, load-transfer
                       #  shape, lean-tracks-N, the gyroscopic-stiffness law that
                       #  retires K_SURF_TILT, launch-attitude DOF, rosette budget,
                       #  no-regression + 3 severed-mechanism self-tests)
  score_tipcontact.py  # tip-contact gate (7 criteria vs closed-form sphere/rolling/
                       #  tilt-sweep/drilling/precession physics + energy ledger,
                       #  + 4 severed-mechanism self-tests — gates tipcontact.py
                       #  standalone, no game code touched)
  score_pocket.py      # Phase P gate (7 criteria + unpaid-dash/centre-rail
                       #  self-tests: C_ROLL_T split no-op edges, rail mesh
                       #  physics vs the g = v_t + rho*w3 constraint,
                       #  park-break, needle anchor/rail locality, archetype
                       #  ordering, rpm response; umbrellas score_tipcontact)
  score_airtime.py     # vertical DOF (airtime) gate (7 criteria + ballistic-
                       #  consistency/continuity/energy-injection self-tests;
                       #  umbrellas score.py/collision/wall/stadium/solo)
  score_quake.py       # quake bit gate (6 criteria + erratic-heading/
                       #  determinism/energy self-tests; umbrellas
                       #  score_drive.py/score_solo.py/score_airtime.py)
  telemetry.py     # trajectory -> behavior tells (revs, parked %, radial occupancy;
                   #  shape-aware for the box stadium's non-radial geometry;
                   #  mech_energy: shared rotational+translational+vertical+PE
                   #  energy formula used by every energy-honesty gate)
  tuning.py        # physics tuning surface: 50-param catalog + JSON config overlay
  score_tuning.py  # tuning gate (5 criteria + determinism/poisoned-catalog self-tests)
  params.py        # tunable constants (Unit 1 orbit + collision + stadium + airtime
                   #  groups; + STADIUM_SHAPE/box-extent constants for the box stadium)
  run_all.py       # pipeline: folder -> precompute -> simulate -> score
godot/
  project.godot
  scenes/Main.tscn
  scripts/Main.gd            # title -> setup (hot-seat, CPU, or solo) -> battle -> result;
                             #  live debounced trajectory preview + launch-spot ghost;
                             #  solo mode: one top, no opponent, telemetry result screen
  scripts/BuilderPanel.gd    # visual combo builder overlay (click-a-layer thumbnail grid)
  scripts/SettingsPanel.gd   # physics tuning overlay (grouped sliders, save/share configs)
  scripts/PipelineClient.gd  # spawns sim/arc_pipeline.py, polls status.json
  scripts/TopBody.gd         # runtime GLB load (real geometry), trajectory posing
  scripts/Playback.gd        # interpolated playback, slow-mo, scrub
  scripts/CameraRig.gd       # free orbit camera, follow modes, jump-to-collision
  scripts/Arena.gd           # bowl (or box), R_out ring, collision markers; geometry
                             #  re-syncs to active stadium tuning (apply_geometry) and
                             #  arena shape (set_shape, solo mode only)
  scripts/TrajectoryLine.gd  # own-preview line (opponent's never drawn — except the
                             #  CPU's locked-in path, revealed by design in CPU mode)
props.json         # Reference A (PagodaCalm) derived fixture
props_ref_b.json   # Reference B (THE FIST) derived fixture (3-part, bit missing)
requirements.txt
CLAUDE.md
README.md
```

`Community Designs/` and `Calibration Data/` (repo root, gitignored) are local dev/test
corpora — not part of the shipped layout. See the "zero bundled top designs" invariant
above. `runtime/` (also gitignored) holds per-session pipeline artifacts (props/stats/GLB/
match JSON, built combos) derived from locally-loaded designs. `tuning/` (also gitignored)
holds the settings panel's saved physics configs + `_active.json` autosave — personal
numbers shared by sending the JSON file, not through the repo.

Godot smoke test (headless, exercises setup -> preview -> match -> battle -> result):
`godot --headless --path godot -- --autopilot P1=<combo folder> P2=<combo folder>`
(`P2=cpu` runs the CPU-opponent flow instead — needs a prior catalog run;
`MODE=solo` runs the solo flow instead — P1 only, no P2 needed; add
`--write-movie frames/f.png --fixed-fps 10` without `--headless` for rendered frames)

---
