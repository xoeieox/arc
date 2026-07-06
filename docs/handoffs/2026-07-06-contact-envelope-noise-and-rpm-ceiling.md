# Handoff — contact-envelope measurement noise is capping the RPM range; fix before scaling substeps

Written 2026-07-06 (Sonnet session, Mac side) for Fable 5. Read alongside `CLAUDE.md`
(especially the Tier-0 reference table and the Beyond-Unit-4 changelog), and
`docs/unit-2-acceptance-criteria.md`. No prior handoff covers this topic directly.

## Goal driving this

Erah wants the sim to eventually release supporting **0-20,000 rpm** launches, matching
the real range they're targeting for the Catalyst/E-Drive launcher project (competitive
Beyblade X play runs 8-10k rpm routinely, 14k with practice — the sim's own
`CPU_LAUNCH_RANGES["spin_rpm"]` in `sim/builder.py:43-48` only spans 2200-4200 today, so
this is a real gap, not a hypothetical one). Two intertwined problems surfaced while
chasing that:

## What we found, in order of discovery

**1. Collision recoil variance ("lottery-like" hit strength) is real, grounded physics —
not a bug — at the 3000 rpm reference launches Units 1-4 were tuned against.** Controlled
phase sweeps (same launch geometry, sweeping each body's initial rotation) on two
independent design pairs (PagodaCalm/THE FIST, and a freshly-built Dran Buster 1 Flat /
Impact Drake 3 Level combo from `Beyblade X STL/`) both show impulse swinging ~3x
(CV≈0.4-0.5) purely from which part of each top's lobed contour happens to be facing the
other at the instant of contact — `sim/battle.py:236-267`'s `phi`/`e_eff` restitution
bonus is geometry-driven, not RPM-driven. Not actionable, just confirms the model isn't
broken at its validated operating point. Same-direction spin also reliably averaged
*higher* mean impulse than opposite-direction across both pairs — so "same-spin hits are
weak" is not a real effect either.

**2. That variance gets categorically worse, not better, above ~4000 rpm, and it's a
resolution artifact, not physics.** `sim/params.py:176` sets `DT_SUB=0.004s`. At 3000 rpm
that's 72°/substep; at 14,000 rpm it's 336°/substep — nearly a full revolution per
substep. `sim/battle.py`'s `_resolve_contact` (`slope_at`/`r_at`, lines ~236-267) samples
contour slope *once* per substep, so at high rpm it's aliasing: it can't tell which of a
design's ~40+ teeth actually swept past during that step. Confirmed by refining `DT_SUB`
16x: at 3000 rpm the impulse distribution converges (CV 0.42→0.38→0.24, same mean) — the
gated physics is trustworthy there. At 14,000 rpm it does **not** converge (mean impulse
roughly halves on first refinement, 34k→17k, and CV keeps climbing, 0.68→0.94, even at
21°/substep) — the numbers reported for anything above ~4-6k rpm this session are not
numerically real.

**3. The root cause is upstream of the integrator: `sim/analyze.py`'s contour extraction
manufactures a large fraction of the "teeth" that the collision code is straining to
resolve.** `r_theta_envelope` (`sim/analyze.py:133-151`) computes, per 1°-of-360 bin, the
*maximum* vertex radius seen **at any height across the entire part's Z-extent**, with
**zero smoothing**, and this exact array is what's saved as `r_env` in `props.json` and
consumed directly by `battle.py`'s `r_at`/`slope_at` for real collision contact — it's not
just a cosmetic stat.

   Rendered top-down mesh projections (colored by height) plus a real product photo
   (`Community Designs/.../PagodaCalm/Pics/`) show why this matters:
   - **PagodaCalm (reported: 8 lobes, roundness 0.060)** — matches its real photo and
     mesh well. It's a flat radial gear-crown at one height, so Z-collapse doesn't distort
     it. Smoothing the 360-bin envelope with a 3°/5°/10° moving-average window barely
     moves the number: **8 → 8 → 8 → 8**. This design's numbers are trustworthy as-is.
   - **THE FIST (reported: 18 lobes, roundness 0.113)** — the mesh is 4 large *curling
     scroll/claw* wings (visibly continuous 3D spirals in the height-colored render, not
     18 discrete teeth). Smoothing collapses the count hard and non-monotonically:
     **18 → 8 → 11 → 4** at 3°/5°/10° windows. That instability is the signature of noise,
     not signal.
   - **Dran Buster (reported: 41-43 lobes, roundness ~0.117)** — same pattern, more
     extreme: **41 → 26 → 16 → 13**. The top-down mesh render shows thin near-radial
     structure (likely internal ribbing/spoke detail from the source CAD) spiking the
     max-per-bin measurement well beyond what the part's visual silhouette suggests.

   Net effect: the collision integrator's required temporal resolution scales with lobe
   count (§2 above), and a meaningful chunk of that lobe count is measurement noise from
   collapsing all Z-heights into one unsmoothed per-degree max. Fixing extraction first
   is cheaper than brute-forcing substep count against inflated numbers — a corrected
   ~10-13 "real" lobe count for THE FIST/Dran Buster needs roughly 3-4x less angular
   resolution per substep than the raw 18-43 does.

## The work, in priority order

1. **Fix `r_theta_envelope`'s noise before touching `DT_SUB` or any collision constant.**
   Two candidate approaches, not mutually exclusive — evaluate both against the
   smoothing-sensitivity table above (regenerate it; method is trivial: circular
   moving-average the 360-bin `r_env` at a few window sizes, recompute
   `roundness`/`lobes`, and pick a treatment where PagodaCalm stays ~unchanged while
   THE FIST/Dran Buster/Impact Drake stabilize instead of collapsing further as the
   window widens):
   - **Smoothing/band-limiting the 360-bin envelope** before the `roundness`/`lobes`
     calc *and* before it's written to `r_env` in `props.json` (this has to reach the
     saved contour, not just the printed stat, since `battle.py` consumes the same
     array). Cheapest, most contained fix.
   - **Restricting the Z-range** `r_theta_envelope` collapses over to a contact-relevant
     band (e.g. around the height where the assembly's max radius actually occurs)
     instead of the full part height. More physically principled, but note the stadium
     model already lets tops tilt/lean dynamically (`docs/stadium-acceptance-criteria.md`)
     — a single fixed analysis-time Z-band is an approximation of which height actually
     contacts an opponent mid-lean, not exact. Treat as a stretch goal if time allows;
     don't let it block the smoothing fix.
   - Whichever you land on, this changes `r_env` for every existing combo, which means:

2. **Update the checked-in Tier-0 reference table in `CLAUDE.md`.** It's explicitly
   documented as "do not author these — read from geometry," so a legitimate extraction
   fix *should* change it — re-derive both references' numbers post-fix and update the
   table plus a changelog line, same style as the existing Beyond-Unit-4 entries.

3. **Re-run the full gate suite and expect some to need re-tuning, not just re-running.**
   `r_env` feeds contact geometry for every unit built on `battle.py`: `sim/score.py`,
   `sim/score_collision.py`, `sim/score_match.py`, `sim/score_stats.py`,
   `sim/score_drive.py`, `sim/score_wall.py`, `sim/score_stadium.py`,
   `sim/score_builder.py`. Constants tuned against the old (noisier) contour —
   `K_LOBE_REST` (3.0), `K_LOBE_SPIN` (0.015), `K_LOBE_SPIN_DRAIN` (0.5),
   `LOBE_SPIN_DRAIN_CAP` (0.03) in `sim/params.py:139-166` — were fit against inflated
   lobe counts and will likely need refitting, not just a green re-run. A gate going red
   immediately after the extraction fix is expected signal, not a regression to panic
   over; get it back to passing by honest re-tuning against the corrected geometry, same
   as any other landed unit's tuning pass.

4. **Only then, re-attack the RPM ceiling.** Re-run the substep-convergence check from
   §2 (sweep `DT_SUB` at a few rpm values, confirm the impulse distribution's mean/CV
   stabilizes rather than drifting) against the *corrected* contours, up through
   20,000 rpm specifically since that's the target ceiling. Expect the required
   substep count to be substantially cheaper than what raw 40+-lobe designs implied
   this session (benchmarked: ~200 substeps/frame runs a 20s battle in ~1.7s, ~12x
   faster than real-time — that headroom should comfortably cover whatever the
   corrected lobe counts actually need; if it doesn't, that's the point to consider an
   analytic/averaged lobe-term over the substep's rotation sweep instead of a single
   instantaneous sample, rather than brute-forcing `DT_SUB` further).
   `CPU_LAUNCH_RANGES`/the Godot launch slider capping at 4200 rpm is a separate,
   smaller follow-up (UI/tuning, not physics) if 20k-rpm play should actually be
   reachable in-game — flag it, don't fold it into this pass unless it's cheap.

## What we're not asking you to do

Don't re-litigate whether the phase-lottery collision variance itself is a bug — §1
above is settled, it's real and it's fine at the validated 3000 rpm operating point.
Don't hand-tune `DT_SUB` upward as a standalone fix without first landing the contour
extraction fix — that's treating the symptom (per the convergence data, it doesn't even
fully converge that way) and burns substep budget resolving noise. Don't build the
dynamic per-lean Z-band contact model as a prerequisite for this pass — it's listed as a
stretch goal, not a blocker. Don't touch `sim/simulate.py` (Unit 1, frozen) or the
Godot-side launch UI beyond flagging the rpm cap.
