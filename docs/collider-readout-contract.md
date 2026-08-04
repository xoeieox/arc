# The Collider Readout Contract — `collider-readout/1`

**Status:** contract file, v1 (2026-08-04). **Source of truth: this repo's
`sim/`.** Every consumer either calls the reference implementation or
implements this schema and pins drift against the fixtures below.

## What this is

One shared definition of "the readout" — the mass/inertia/contour/tip numbers
and the derived stat panel that every Inertia surface shows for a top design.
The rule that motivates it: **the number on the design screen and the number
in the battle are the same number by construction.** There is exactly one
reference implementation (Arc's `sim/`); anything that cannot shell out to it
is a *second implementation of this contract* and must prove agreement.

## Named readers (per the no-dark-pipelines rule)

| Consumer | How it consumes |
|---|---|
| Arc Designer readout + findings panel | shells out to `sim/precompute.py` / `sim/stats.py` (reference impl, via `designer/analyze_bridge.py`) |
| Arc battles (`sim/battle.py`, `sim/match.py`) | reads `props.json` directly |
| Analysis card (`sim/render_card.py`) | calls `stats.compute_stats` on the same props |
| Inertia website client-side analyzer | **second implementation** (browser): implements §Props + §Stats below, pinned by §Fixtures |
| Website head-to-head compare | same client implementation, two designs |

## Inputs

A **combo folder**: STL parts sharing one CAD origin, stacked tip-at-z≈0.
Material is inferred from filename tokens (`metal`/`steel`/`iron` → steel
7.85 g/cm³, else plastic 1.20 g/cm³) — see `sim/analyze.py`. A bit part is
identified by the `bit` token; its tip family by `point`/`ball`/`flat`
tokens or measured tip metrics.

## Props schema (`props.json`, emitted by `sim/precompute.py`)

| field | type | meaning |
|---|---|---|
| `name` | str | combo folder name |
| `total_mass_g` | float | Σ per-part mesh volume × material density |
| `I_spin` | float | spin-axis moment of inertia, g·mm² (real tensor, spin axis by the odd-one-out principal-axis rule) |
| `I_mid`, `I_tilt` | float | transverse principal moments, g·mm² (their split is the static-imbalance signal) |
| `principal_axes` | 3×3 | principal axis matrix |
| `com_height_ratio` | float | COM z over total stack height (0 = grounded) |
| `r_env` | float[360] | contact envelope r(θ), mm, 1° bins, band-limited to circular harmonics 0–24 (`R_ENV_HARMONICS_MAX`) — the array battle contacts resolve against |
| `bit_tip` | str | `point` \| `ball` \| `flat` \| `unknown` |
| `tip_r_flat_mm` | float | measured tip facet radius |
| `tip_r_curv_mm` | float | measured tip curvature radius |
| `mu_tip` | float | tip friction coefficient (material/type mapped) |
| `n_parts` | int | part count analyzed |

Invariants a second implementation must reproduce:
- per-part volumes are summed — parts must be volume-disjoint; overlap
  double-counts mass (upstream tools guarantee disjointness).
- `r_env` binning: vertices binned per degree; the contour must be sampled
  denser than 1° and off the degree grid, then band-limited (harmonics 0–24)
  — the raw per-degree max manufactures phantom lobes from internal ribbing.
- spin axis: the "odd one out" principal moment (the one most separated from
  the other two) is the spin axis; `I_spin` is its moment.

## Stats schema (`sim/stats.py` — STAT_DEFS is normative)

Reference scales (`REF`) are the Tier-0 Reference A measurements (PagodaCalm;
measured, never authored): `mass_g 44.6`, `I_spin 15680`, `roundness 0.060`,
`com_height_ratio 0.242`. Score 50 ≡ Reference A on that axis.

| stat | formula (from STAT_DEFS, the in-code source of truth) |
|---|---|
| `weight_g` | `total_mass_g` |
| `size_mm` | `mean(r_env)` |
| `stamina` | `50 · (I_spin/total_mass_g) / REF.I_per_mass` |
| `attack` | `50 · (roundness/REF.roundness) · sqrt(lobes/8)`, `roundness = std(r_env)/mean(r_env)`, `lobes` = local maxima above mean+0.5·std |
| `defense` | `50 · (mass/REF.mass) · ((1−com_h)/(1−REF.com_h))` |
| `balance` | `100 · (1 − com_height_ratio)` |

If `STAT_DEFS` in `sim/stats.py` and this table ever disagree, the code is
right and this file has rotted — fix the file, version-bump the contract.

## Fixtures and the drift-pinning method

Fixtures (checked into this repo — derived numbers, not meshes):
- `props.json` — Tier-0 Reference A (PagodaCalm), 4 parts
- `props_ref_b.json` — Tier-0 Reference B (THE FIST), 3-part derivation

A second implementation pins drift by:
1. Reproducing the **stats** table from each fixture's props exactly
   (pure arithmetic — tolerance 1e-9 relative).
2. Reproducing the **props** from meshes it can load: run any locally
   available combo through both implementations; require
   `total_mass_g`/`I_spin`/`I_mid`/`I_tilt`/`com_height_ratio` within 0.5%
   relative and `r_env` within 0.5% RMS relative to the reference. (Meshing
   and binning differences dominate; the band-limit must match exactly.)
3. Recording the reference implementation's git SHA it was pinned against.
   Any Arc-side change to `sim/analyze.py`'s measurement path bumps this
   contract's minor version; consumers re-pin.

## Versioning

`collider-readout/1`. Additive fields are minor; changing any formula,
binning, band-limit, density table, or the spin-axis rule is major and
requires re-pinning every second implementation.
