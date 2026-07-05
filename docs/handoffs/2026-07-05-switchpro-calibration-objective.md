# Handoff — SwitchPro/Beyblade-X-STL calibration pass (next objective)

Written 2026-07-05 (Sonnet session, Mac side) for Fable 5. Read alongside `CLAUDE.md`,
`docs/playable-state-scope.md`, and this session's landed work: commit `8bb6fae`
("tilt-dependent grip + radial bite") plus its matching changelog entries in
`docs/drive-acceptance-criteria.md` and `docs/stadium-acceptance-criteria.md`.

## Why now

The bit-tip contact model just changed from "constant normal force, purely tangential
drive" to a tilt-dependent grip factor plus a genuine radial climb/bite term
(`K_TIP_BITE`, per-body `tip_bite`). All the new constants (`K_TIP_BITE=0.10`,
`TIP_BITE_DEFAULT=0.3`, and the existing `mu_tip`/`tip_r_flat_mm`/`tip_r_curv_mm`) are
currently **defaults, not measured** — `tip_bite` in particular has no geometry-derived
source at all yet (`sim/analyze.py`'s `tip_metrics()` only derives the other three).
This is the intended next step flagged in that changelog: a model that responds to real
contact geometry is what makes real calibration data useful, instead of curve-fitting
a constant-coefficient model.

Two local, gitignored corpora now exist for exactly this:

- **`Beyblade X STL/`** — real Beyblade X part meshes from Dustin (a community
  collaborator), just added and gitignored this session (see `.gitignore` diff in
  `8bb6fae`'s follow-up). Physical copies of these parts also exist offline (Erah has
  them), so behavior can eventually be spot-checked against a real top, not just a CSV.
- **`Calibration Data/SwitchPro/`** — SwitchPro's real friction/inertia/collision
  measurements (pulled 2026-07-02, see that folder's own README and
  `project/arc-unit-2-switch-pro-foldin-2026-07-01` in mem.db for background). This is a
  friction-torque-based model derived from studying the physical parts — a different,
  more physically grounded shape than Arc's phenomenological constants.

Both corpora reference the **same real part line** heavily — this is the first chance to
calibrate Arc's contact physics against independently-measured ground truth instead of
tuning blind against the two Tier-0 references (PagodaCalm, THE FIST) alone.

## What's blocking a straight run right now (checked this session, not yet fixed)

1. **File format mismatch.** `Beyblade X STL/` contains `.obj` files, not `.stl`.
   `sim/analyze.py`'s `scan_folder()` (`sim/analyze.py:81-97`) hard-filters to
   `ext != ".stl"` and skips everything else — right now these files are invisible to
   the whole pipeline. `trimesh.load()` (used at `analyze.py:70-78`) generally handles
   `.obj` fine, but this needs verifying on Dustin's actual files (units/scale, whether
   they're watertight, whether `fill_holes()` behaves) before trusting derived numbers —
   don't assume a clean load just because the format is supported in general.
2. **Catalog shape mismatch.** The folder is organized by **part category**
   (`Bit/`, `Blade/`, `Ratchet/`, `Primary/`, `Auxiliary/`, `RIB/`, `Lock Chip/`), each
   holding many individually-named part files — a parts catalog, not per-combo folders
   like `Community Designs/PagodaCalm` etc. `sim/combo.py`'s corpus scanner
   (`scan_corpus()`, ~`sim/combo.py:73` onward) already has a "loose category folder"
   concept for exactly this shape, but only recognizes `Blade`/`Bit`/`Ratchet` — verify
   whether `Primary`/`Auxiliary`/`RIB`/`Lock Chip` map cleanly onto that 3-part model or
   represent a real structural difference in the X-series part system (e.g. a two-piece
   blade, or an added locking part) that `combo.py`'s combo-builder doesn't have a slot
   for yet. Don't guess the mapping — inspect a few real meshes/measurements to confirm
   before writing any code that assumes it.
3. **No existing calibration target for `tip_bite`/`K_TIP_BITE` specifically.**
   SwitchPro's friction data (`Basic FrictionInertia.csv`, `Plot FrictionInertia.csv`)
   covers spin-decay/dash-speed, not radial climb/wall-riding — there's no obvious
   "how much does this bit let you climb the dish" measurement to fit against directly.
   Options worth considering (pick with judgment, not by default to the first one):
   category-level defaults derived from bit *shape* via `tip_metrics()` (e.g. a real
   geometric "gear tooth" surface vs. smooth curvature, if that's measurable from the
   mesh), or treating `tip_bite` as still-phenomenological for now and only fitting
   `mu_tip`/`tip_r_flat_mm`/`tip_r_curv_mm` against SwitchPro's real numbers this pass.

## What's directly usable once the format/catalog gap is closed

- **Bit code cross-reference.** `Calibration Data/SwitchPro/Combo Index.csv` and
  `Combo Comparison.csv` reference bits by a short code (visible in the header rows).
  Several of Dustin's `Bit/` filenames (generic type names already used in Arc's own
  code, e.g. `mu_tip`'s point/flat/rubber categories) look like plausible matches for
  those codes by name. **Verify the code legend explicitly** (there should be an
  authoritative Beyblade X bit-code reference — don't infer the mapping purely from
  eyeballing similar-sounding names) before joining any numbers across the two corpora.
- **`Part Catalog.csv`** has real bit `Mu` values per part — once joined to a specific
  mesh, this is a direct measured target for `mu_tip`, replacing `MU_TIP_MAP`'s current
  guessed per-category constants (`sim/analyze.py`, `MU_TIP_MAP`).
- **`Basic FrictionInertia.csv`** has one fully worked friction-torque derivation
  (mass/inertia/Mu/contact-area/spin-time) — useful as a check that Arc's derived
  `alpha_tip`/`K_TIP_TORQUE` drain, once fed a real bit's measured geometry, produces a
  spin-time in the right ballpark, not just internally self-consistent gate numbers.
- **`Plot FrictionInertia.csv`**'s real RPM-decay time series is a real curve shape to
  compare Unit 1's/the Coulomb-drain's decay curve against.

## IP boundary — read before touching either corpus

Both folders are local-only and gitignored for a reason (`CLAUDE.md`'s "zero bundled
top designs" invariant, extended to calibration data). Generic part-type names already
used in Arc's own code (flat/point/needle/rubber, etc.) are fine. **Blade design names
and any licensed-character names in the SwitchPro CSVs are not** — never let those
strings land in shipped code, UI copy, commit messages, or even a checked-in doc like
this one. If a derived, anonymized constant needs to be checked in (the way the Tier-0
table in `CLAUDE.md` already is), strip it down to numbers + generic category labels
before it lands — same treatment as the existing Tier-0 reference table.

## What we're not asking you to do

Don't force the existing 3-part (`Blade`/`Ratchet`/`Bit`) combo model to fit if the
X-series catalog genuinely doesn't map onto it — flag the real structural gap in a
reply to this doc instead of picking an arbitrary mapping and silently proceeding. Same
for `tip_bite`: if there's no honest way to derive it from either corpus this pass, say
so and land the `mu_tip`/geometry calibration alone rather than inventing numbers to
look complete.
