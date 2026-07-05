# Handoff — pool corpus is unblocked; here's the highest-impact next work

Written 2026-07-05 (Sonnet session, Mac side) for Fable 5. Read alongside `CLAUDE.md`,
`docs/playable-state-scope.md`, and the prior handoff this one supersedes-in-part:
`docs/handoffs/2026-07-05-switchpro-calibration-objective.md` (commit `6473860`, this
session, closes blockers #1 and #2 from that doc — read it first for full background on
*why* the SwitchPro calibration pass matters).

## What changed since that doc

Blockers #1 (`.obj` invisible to the pipeline) and #2 (category-pool corpus shape not
recognized) are fixed:

- `sim/import_pool_corpus.py` (new) converts a category-pool corpus (flat `Blade/`,
  `Ratchet/`, `Bit/` dirs, parts pooled across designs rather than bundled per-design) into
  Arc's mm / Z-spin-axis STL convention. It fixes three real issues found in
  `Beyblade X STL/` specifically: a Y-up axis convention (source's thin/spin axis was Y,
  not Z — corrected with a proper 90 deg rotation about X, no mirroring), a ~100x unit
  scale mismatch (raw coords were in some non-mm unit; confirmed by cross-checking that
  bit/ratchet/blade diameters nest together sensibly only at that scale), and a material
  tag that lives in the OBJ's internal `g Blade_metal` group name rather than the filename
  — `sim/analyze.py`'s material inference is filename-only, so a naive rename silently
  undercounted mass by >2x in a test build (16.8g -> 40.2g once fixed) before this was
  caught. Run it with `--source "Beyblade X STL" --dest "Beyblade X STL/_normalized"
  --scale 100.0 --y-up` to reproduce the normalized corpus (gitignored, not checked in).
- `sim/combo.py`'s `scan()` now recognizes this pool layout natively (see
  `_scan_pool_layer`), so `python sim/combo.py scan --corpus "Beyblade X STL/_normalized"`
  plus the existing `list`/`build` commands work against it unmodified.
- Validated: 57 of 59 blade designs, and 45 of 47 bits, freely combine with the shared
  bit/ratchet pool through the *existing, unmodified* assembly validator. Two blade
  designs (Aero Pegasus, Crest Leon) and two bits (Gear Needle, Glide) are off-origin in
  the source data itself — self-consistent internally, just not centered on the shared
  frame — and get correctly rejected rather than silently producing wrong physics. Leave
  those alone; don't build per-part alignment to force them in (forbidden by the
  no-per-part-alignment invariant, and the existing "some pairings are impossible" outcome
  is the intended behavior here).

Blocker #3 from the prior doc — no calibration target for `tip_bite`/`K_TIP_BITE` — is
still open, unchanged. The bit-code cross-reference between `Calibration Data/SwitchPro/`
CSVs and `Beyblade X STL/Bit/` filenames also still needs verification against an
authoritative source, not name-similarity alone (also unchanged from the prior doc).

## Highest-impact next work, in order

1. **Run the actual SwitchPro calibration pass — this is now unblocked and is the
   highest-leverage thing on the table.** Both corpora (real parts + real measured
   friction/inertia data on the same part line) exist and the pipeline can finally ingest
   both. Concretely: verify the bit-code legend in `Calibration Data/SwitchPro/Combo
   Index.csv`/`Combo Comparison.csv` against an authoritative source, join `Part
   Catalog.csv`'s measured `Mu` values to specific converted bit meshes, and refit
   `MU_TIP_MAP` (`sim/analyze.py`) against real numbers instead of the current guessed
   per-category constants. Use `Basic FrictionInertia.csv`'s worked derivation and `Plot
   FrictionInertia.csv`'s RPM-decay curve as sanity checks that the *shape* of Arc's decay
   model, not just its gate-passing numbers, matches something real. This is the first
   chance to replace blind tuning against the two Tier-0 references with ground truth —
   don't let it sit blocked a second session in a row now that the format/catalog gap is
   closed.
2. **A dumb (non-learning) AI opponent for solo play.** Explicitly named in
   `docs/playable-state-scope.md`'s "beyond Unit 4" tier and still missing — grep confirms
   `godot/scripts/Main.gd` has hot-seat two-player setup and a working `FileDialog` picker,
   but no AI-driven P2 path. This is the last piece needed for a genuinely solo-playable
   loop (title -> pick a design -> battle -> result, without needing a second human), and
   it's cheap relative to its impact: `sim/battle.py`/`sim/match.py` already run
   deterministically from a props/launch-log input, so "AI" here can be as simple as a
   scripted launch-parameter chooser, not a real opponent-modeling system — don't
   over-build this into something learned or adaptive, that's out of scope.
3. **Minor: recheck Aero Pegasus / Crest Leon / Gear Needle / Glide if Dustin can
   re-export them.** Not worth chasing in-repo (no per-part alignment allowed), but if the
   source files get re-exported centered, they'd add to the usable pool for free. Don't
   spend build-agent time on this beyond noting it — it's a data problem, not a code
   problem.

## What we're not asking you to do

Don't re-derive or re-justify the axis/scale fixes in `import_pool_corpus.py` — they're
validated (cross-checked part-to-part nesting, confirmed against the tip-at-min-z
convention used everywhere else). Don't build alignment logic for the four off-origin
outliers. Don't invent a `tip_bite` calibration number if neither corpus honestly supports
one this pass — say so explicitly and land the `mu_tip` refit alone, same guidance as the
prior handoff.
