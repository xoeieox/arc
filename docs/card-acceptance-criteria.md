# Analysis Card — Acceptance Criteria

Per `docs/handoffs/2026-07-06-design-analysis-card.md`: a shareable, visual,
physics-grounded analysis card for ANY combo folder (1..N STL parts) or single
part, rendered locally by `sim/render_card.py` against `sim/analyze.py`'s
existing output. The old Design Analyzer vision's card-rendering core only —
no web platform, no accounts, no gallery, no percentile database, no hosting.

Gate: `sim/score_card.py` (same `[PASS]`/`[FAIL]` report + exit-code contract
as the other score scripts; anti-gaming self-tests run first and abort with
SCORER ERROR).

**Hermeticity note.** The handoff phrases criterion 1 in terms of the two
Tier-0 reference designs. Those live in the local, gitignored dev corpus
(zero-bundled-designs invariant), so — following `score_builder.py`'s
precedent — the gate's mandatory criteria run on generated SYNTHETIC
archetypes (original procedural meshes mirroring the references' measured
character: a grounded smooth steel-rim defender, a tall spiky-lobed
attacker). When the real reference folders are present locally the gate ALSO
runs them (criterion 1b) and they must then pass; on a machine without the
corpus that check reports SKIPPED without failing the gate.

---

## Criteria (all must pass)

**1. Distinct archetypes -> visually distinct, correctly-typed cards.**
PASS if the defender-archetype and attacker-archetype cards both render, their
PNGs differ, their type badges resolve to DEFENSE and ATTACK respectively, and
their heatmaps' radial mass profiles (the card's machine-readable heatmap
summary, `heat.radial_profile`) show clearly different mass concentration —
the rim-weighted defender must carry at least 0.15 more of its mass fraction
in the outer third than the attacker.

**1b. (When the local corpus is present.)** The real Tier-0 references render,
PagodaCalm types DEFENSE, THE FIST types ATTACK, both PNGs are valid and
mutually distinct, and each card's mass matches the Tier-0 table (±2%).

**2. A single-part folder produces a valid card via canonical pose.**
PASS if (a) a lone oblate part (one disk-like STL in a folder) and (b) a lone
prolate part (a driver-bit-shaped STL, deliberately exported lying on its
side) both produce valid cards with no crash and no degenerate render: PNG
exists and is non-trivially sized, the voxelized heatmap mass equals the
part's mesh mass (±2%), and the sideways bit is stood upright by the
principal-axis pose (its side-projection grid must be taller than wide).
The pose must come from the existing odd-one-out principal-axis-of-inertia
routine (`precompute.spin_axis_align_transform`) — no separate heuristic.

**3. Zombie test: the card is geometry-derived, not cached.**
PASS if a deliberately different degenerate geometry (uniform-density sphere)
renders a card whose stats and heatmap visibly change: its COM height ratio
reads near-spherical (> 0.8) while both archetypes read grounded (< 0.5), its
mass matches its own mesh (not either archetype's), and its radial mass
profile differs from the defender's. Proves no stat/heatmap is hardcoded from
the two known references.

**4. No new runtime dependencies.**
PASS if a full render round-trip completes without importing anything beyond
requirements.txt (numpy, trimesh, matplotlib) — specifically `scipy` must not
be loaded (trimesh's own voxel fill needs it; the card uses a numpy flood
fill instead).

**5. Local files only, deterministic.**
PASS if a card renders successfully while socket creation is disabled (no
network path anywhere in the render), and rendering the same folder twice
yields an identical card data block (same stats, type, heatmap summary).

---

## Anti-gaming self-tests (run first, abort on failure)

- The radial-profile "differs" detector must NOT pass two identical profiles.
- The PNG validity detector must reject a missing and a truncated file.
- The type classifier must reject-to-BALANCE a scores-all-equal input (the
  spread rule actually runs, not a constant argmax).

---

## What this does not cover

Percentile ranking against a design population (registry territory), general
cross-designer part registration, Zephyr/attribution, web anything — all
explicitly out of scope per the handoff and `docs/playable-state-scope.md`.
The type badge is calibrated from exactly two reference designs and is
labeled approximate ON the card; re-anchoring those thresholds as the
physics calibration matures is expected and does not require re-gating
(`TYPE_CALIBRATION` in `sim/render_card.py` is the single tunable surface).
