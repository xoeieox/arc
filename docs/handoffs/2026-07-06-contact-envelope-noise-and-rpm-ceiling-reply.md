# Reply — envelope noise fixed, RPM ceiling removed (0-20k rpm converges)

Written 2026-07-06 (Fable 5), replying to
`2026-07-06-contact-envelope-noise-and-rpm-ceiling.md`. All four work items landed,
in the handoff's priority order. All 8 gates pass at the final configuration.

## 1. Extraction fix: harmonic band-limit (landed)

`sim/analyze.py`'s `r_theta_envelope` now keeps circular harmonics 0-24 of the 360-bin
contour (`R_ENV_HARMONICS_MAX=24`, applied before the stats AND before `r_env` is
saved — battle.py consumes the corrected array). Regenerated smoothing-sensitivity
table (lobes; raw matches your session's numbers):

```
                 raw   MA-3  MA-5  MA-10   FFT-36  FFT-24  FFT-16
PagodaCalm         8      8     8      8        8       8       8
THE FIST          18      7    10      5        7       5       5
Dran Buster 1F    43     25    18     12       15      12      10
Impact Drake 3L   46     17     9      7       14       8       6
```

Why FFT-24 over the alternatives you proposed:
- **Moving average / Gaussian**: erode PagodaCalm's roundness (0.060 -> 0.043-0.045 at
  useful windows) and give non-monotonic lobe counts vs window (your 18->8->11->4
  observation reproduced). FFT keeps the clean reference at 8 lobes / 0.057 roundness
  across every cutoff and plateaus the noisy designs.
- **Z-band restriction (your stretch goal): measured WORSE, not just deferred.** A band
  around the max-radius height (±10%/±20% of assembly height) yields 44-54 lobes and
  2x the raw max slope — fewer vertices per bin makes the per-degree max *more* jagged.
  Don't revisit without a different formulation.
- The band limit is what turns "required substep resolution" into a known quantity:
  no contour content finer than a 15-degree period, at any rpm, for any design.

Corrected reference numbers: PagodaCalm 8 lobes (unchanged — its gear crown is real),
roundness 0.057; THE FIST 5 lobes (4 scroll wings + tail), roundness 0.107. Your
"corrected ~10-13" estimate for Dran Buster landed at 12 (FFT-24).

## 2. Tier-0 table updated (done)

CLAUDE.md table re-derived + changelog added. Note it's now the 3-part FIST derivation
(bit STL still missing). Fixtures `props.json` / `props_ref_b.json` regenerated;
`trajectory.json` re-simulated to match.

## 3. Gate suite (all green; two honest refits)

Against the band-limit alone, all 8 gates passed with zero constant changes — your
"expect re-tuning" prediction was actually triggered by step 4's substep refinement,
not the extraction fix:

- `K_LOBE_SPIN` 0.015 -> 0.004, `K_LOBE_REST` 3.0 -> 1.0 (fine-dt contact detection
  strikes tooth faces systematically; old gains blew crit1's restitution bound).
- Spin-steal reformulated impulse-proportional (`K_STEAL_LEVER_MM=0.2` replaces
  time-rate `K_STEAL`): real sub-ms contact durations made a per-second rate integrate
  to ~zero (crit2 red). Semantics (fast->slower only, donor budget, efficiency)
  unchanged. Details in `docs/unit-2-acceptance-criteria.md`'s new changelog entry.

## 4. RPM ceiling: removed via contact-gated substep refinement

Landed in `sim/battle.py`: frames where any live pair could touch (surface gap <
margin + combined frame travel) run at a spin-resolving substep — no body rotates more
than `CONTACT_ROT_MAX_DEG=1.0` per substep, ceiling `N_SUB_CONTACT_MAX=2400` (= exactly
1 deg/substep at 20k rpm). All other frames, and every single-body sim (the live
preview), keep the 4ms base — preview latency untouched (score_builder crit5: 0.079s).
Gating is state-dependent only; replay determinism holds.

Convergence evidence (episode-summed first-encounter impulse — a single substep's J is
scheme detail, the episode sum is the physics — over golden-angle phase pairs, which
don't alias against any lobe period; Tier-0 pair, head-on):

- Fixed-dt ladders first established where the distribution stops moving: at 10k rpm,
  0.94 deg/substep sits within 1.3% of a 2x-finer reference (N=64), while
  1.9 deg/substep is still -12% biased. Hence the 1-degree cap (your 2-3x-cheaper
  prediction from corrected lobe counts was right in spirit; the residual driver at
  fine dt is the impulse/de-penetration episode dynamics, not contour sampling).
- Shipped policy vs 2x-refined (cap 0.5 deg), N=32 per cell:
  3k: +0.0% | 10k: -0.1% | 20k: -0.6% mean difference; CV 0.03/0.09/0.15.
- Old contours at the same fine resolutions still swung 10-30% between levels at
  10k-20k — both fixes were needed, in the order you specified.
- The old fixed 72 deg/substep wasn't converged even at 3000 rpm: -24% mean bias, and
  most of the "phase lottery" CV was extraction noise (old contour CV 0.20-0.40 at
  fine dt vs 0.03-0.09 corrected). Hit consistency at the validated operating point
  improved as a side effect.

Cost: 20s default battle = 1.44s wall at 3k rpm (13.9x realtime), 3.64s at 20k rpm
(5.5x realtime). No analytic/averaged lobe-term needed — the headroom held.

## Follow-up flagged (not folded in, per the handoff)

The in-game caps are now the only 20k blockers: Main.gd's spin slider (1500-4500) and
`CPU_LAUNCH_RANGES["spin_rpm"]` (2200-4200). Flagged as a separate UI/tuning task
(spawned as a background-task suggestion). Expect high-rpm *feel* tuning there —
20k-rpm knockback is dramatic by design of the gear-tooth term.
