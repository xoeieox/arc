# Arc — Analysis Card Unit

## Goal
Generate a shareable "analysis card" image for any combo folder (1 to N STL parts) —
a visual, physics-grounded artifact: mass-distribution heatmap, key stats, type-
classification badge. Must work for a SINGLE part alone (e.g. just a blade) and for
a FULL combo (all parts together), using the same code path.

## Why
An old Inertia vision doc (Design Analyzer, 2026-03) proposed exactly this: a
shareable analysis card, "like a baseball card for battling tops." That vision
bundled it with a full web platform (accounts, gallery, percentile database) — none
of that is in scope now. We want ONLY the card-rendering core, running locally
against sim/analyze.py's existing output. No new backend, no accounts, no hosting.

## Build on what already exists — do not rebuild it
- sim/analyze.py is the ground truth for every number on the card (mass, I_spin,
  COM height ratio, r(theta) contact envelope). Never author a stat the analyzer
  doesn't produce.
- You already built orientation-detection-from-mass-distribution for the physics
  sim. Reuse that exact routine for card pose: align each part's principal axis of
  inertia to vertical for a canonical camera-facing orientation. Do not introduce a
  separate alignment heuristic, and do not use photographed assembly instructions
  as a reference — that's a physical snap-fit mechanism for one product, not the
  same problem as aligning mesh files.
- Combo-folder convention: parts already share a CAD coordinate origin (CLAUDE.md
  hard invariant). For combo cards (>1 part), do NOT attempt general-purpose part
  registration between independently-modeled files — just render what's already
  positioned, same as analyze.py already does for physics. A single-part folder is
  just the N=1 case of the same convention; no special-casing beyond canonical pose.

## Explicitly NOT in scope this pass
- No web platform, accounts, Supabase, public gallery, or hosting.
- No percentile ranking against a population of designs (needs a corpus/db — that's
  registry territory, deferred).
- No general cross-designer part registration/alignment-solving.
- No Zephyr/attribution, no Inertia registry work of any kind (standing invariant).

## Deliverable
sim/render_card.py (or similar) — given a combo folder, output a card image
(PNG/SVG) with:
1. Mass-distribution heatmap (mesh voxelization + density mapping — trimesh
   handles this natively, already a dependency, no new library needed unless you
   hit a real gap — if so, name it explicitly rather than silently vendoring
   something)
2. Stats block: total mass, I_spin, COM height ratio, contact-lobe count/roundness
   — pulled straight from analyze.py output
3. Type-classification badge (attack/defense/stamina/balance) — derive thresholds
   from the two existing references (PagodaCalm = grounded defender, THE FIST =
   heavy spiky attacker/stamina) and generalize conservatively. Label it
   approximate/tunable — the physics-fidelity calibration gap is still open, don't
   let the card imply more precision than the sim currently has.
4. Per-part breakdown when the folder has >1 part (name + material inferred from
   filename, matching existing convention)

Visual style: reuse the "data card" aesthetic already designed for Inertia's Arena
cards (5:7 aspect ratio, stat bars, bold typography, type badge, brand-neutral
geometric accents) as an aesthetic reference ONLY — no dependency on that codebase,
no copyrighted artwork, no bit-beast-style character art.

## Acceptance criteria (headless-testable, matches the Unit-1/2 gate pattern)
1. Running against the two checked-in reference combos (PagodaCalm, THE FIST)
   produces two visually distinct cards whose heatmaps clearly differ in mass
   concentration, matching their known archetypes.
2. Running against a single-part-only folder (one part from either reference)
   produces a valid card via the principal-axis canonical pose — no crash, no
   degenerate render.
3. Zombie test: swap in a deliberately different/degenerate geometry (e.g. a
   uniform-density sphere) and confirm the heatmap and stats visibly change —
   proves the card is geometry-derived, not cached/hardcoded from the two known
   references.
4. No new runtime dependencies beyond requirements.txt (numpy, trimesh,
   matplotlib) unless something is genuinely missing.
5. Output is local files only — no server, no network calls, no new service.

## Note if Unit 4 already exists in your build
If a text-only derived-stats panel (Unit 4) is already done, extend it into this
visual card rather than duplicating the read-from-analyze.py pipeline. If not,
this supersedes it.
