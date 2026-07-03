# Unit 4 — Read-Only Derived-Stats Panel: Acceptance Criteria

Same spirit as Units 1-3's gates. The thesis this unit exists to make literal: a top's
competitive character is an *emergent consequence of its physical shape*, never a
hand-authored balance number (`docs/collider-design-brief.md` §8). The acceptance criteria
below exist to catch the one way this unit quietly breaks that thesis — a stat sneaking in
that isn't actually traceable to geometry.

A `sim/score_stats.py` implementing this (same `[PASS]`/`[FAIL]` report format as the
other score scripts) is Unit 4 deliverable work, not pre-built here.

---

## Criteria (all must pass)

**1. Every displayed stat has a documented source field and formula.**
PASS if there is a written mapping — stat name → the `props.json` field(s) it reads →
the formula applied — for every stat the panel shows, and a test/grep confirms no numeric
literal exists that overrides or hand-tunes a value per specific design (e.g. no
`if name == "THE FIST": attack = 9` style special-casing anywhere in the panel code).

**2. Changing the input geometry changes the displayed stats.**
PASS if running the panel against two different combo folders with different real geometry
(use `Community Designs/` for this — dev-time only, per CLAUDE.md's BYO-assets invariant)
produces different stat values, and those differences track the underlying prop deltas in
the expected direction (e.g. higher `I_spin` input produces a higher stamina/defense-coded
stat, not a random or constant one). This is Unit 4's version of Unit 1's zombie test:
if two very different tops produce identical stats, the panel has silently stopped reading
geometry.

**3. No stat requires data the pipeline doesn't already derive.**
PASS if every stat shown is computable from `precompute.py`'s existing output schema. If a
proposed stat needs geometry data not currently derived (e.g. a new contour metric),
extend `analyze.py` to derive it — don't author the number as a stand-in while the
extraction gets worked out later; a stat with no real source is exactly the failure mode
this unit exists to prevent.

**4. The panel operates on whatever was loaded, never a bundled example.**
Same BYO-assets contract as Unit 3 criterion 5: the stats panel reads whatever combo folder
was loaded at runtime. PASS if there is no code path where the panel falls back to
rendering a hardcoded or shipped example top's stats.

---

## Anti-gaming self-test (run first, before scoring anything real)

- **Degenerate-input case:** feed the panel a fabricated `props.json` with all-zero or
  otherwise degenerate values (zero mass, zero `I_spin`, flat `r_env`). Assert the panel
  either shows the honestly-degenerate result (e.g. all stats bottomed out) or errors
  clearly — assert it does *not* produce a plausible-looking stat block from garbage input,
  which would mean the display has a fabrication path independent of the real props.
- **Identical-input case:** feed the panel the same `props.json` twice. Assert the output
  is byte-identical both times — a stats panel with any hidden randomness or hidden state
  contradicts "every number is read from geometry."

---

## What this does not cover

Balance/competitive-fairness tuning does not apply here — there is no "balance," that's
the whole thesis (§8). Stat history, progression tracking, or any form of meta-progression
across matches is out of scope — see `docs/playable-state-scope.md`.
