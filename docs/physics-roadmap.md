# Arc physics roadmap — rooting the handwaved parts

**Living document.** Started 2026-08-05 from the owner's dependency-ordered
roadmap; edited after each phase lands. **Amend it in place** — move items
between sections, rewrite estimates, and record falsifications in §7 rather
than deleting them. The point is that a fresh session can read this one file
and know what is true, what is next, and what has already been tried and
failed.

**Last edited:** 2026-08-05, after Phase 2 + the reference-stadium sizing pass.

---

## 0. How to use this

* §1 is the current state in one table. Read it first.
* §2 is **the blocker** — the single thing most worth solving next.
* §3-§5 are the remaining work, ordered by dependency.
* §6 is what is blocked on owner evidence, in the ratio-and-yes/no format
  that has actually converted into gate criteria.
* §7 is the falsification graveyard. **Check it before deriving anything** —
  five load-bearing beliefs have already been measured false, two of them
  after they had routed weeks of work.
* §8 is the reference stadium sizing, derived from owner-supplied dimensions.
* §9 is the short list of owner-established facts that are easy to forget.

Every phase that lands gets: a gate script in `sim/`, an acceptance-criteria
doc in `docs/`, a handoff in `docs/handoffs/`, and an entry here.

---

## 1. Where things stand

| phase | status | gate |
|---|---|---|
| **1 — spin-axis alignment + a real normal force** | **LANDED** 2026-08-05. Normal force rooted in the surface constraint. Alignment **falsified** (§7.1) and `contact_tilt_factor` retired. Launch attitude DOF added. | `score_alignment.py` 7/7 |
| **2 — stadium as geometry, not a spring** | **LANDED** 2026-08-05, *first item only*. Exact constrained radial dynamics; boundary wall is a real surface; ring-out is emergent overshoot. The `g/2` containment ceiling **falsified** (§7.3). Zone sizing and the return rail deferred — see 2b/2c. | `score_stadium_geometry.py` 7/7 |
| **2b — size the three zones** | **DERIVED, not landed.** Owner supplied reference dimensions 2026-08-05; §8 has the mapping and a measured candidate config. Cannot be validated behaviourally or made default until Phase P — see §8.4. | — |
| **2c — the return rail** | **BLOCKED** on rail mechanics (§6.2). | — |
| **P — the pocket park** *(new; see §2)* | **NOT STARTED.** Now the biggest single obstacle. | — |
| **F — the flip** *(new; see §3)* | **NOT STARTED.** Five staged flags, one re-anchor job. Gates Phase 3 and 5. | — |
| **3 — recoil from geometry** | **NOT STARTED**, blocked on F by design. | — |
| **4 — vertical contact + the rattle** | **NOT STARTED.** Demoted in urgency by §7.3 — see §5.1. | — |
| **5 — calibration rig** | **NOT STARTED**, blocked on F. | — |
| **X — measurement hygiene in `analyze.py`** | **NOT STARTED.** Independent of everything; cheap. | — |

### The staged-flag ledger

Five mechanisms are implemented, gated and shipping **off**. All change the
same observables, so they are one re-anchor job (§3), not five.

| flag | default | what it turns on | landed |
|---|---|---|---|
| `SLOPE_CONTACT_FRAME` | 0 | tip contact solved against the local dish normal instead of world vertical | 2026-08-05 |
| `C_ROLL` | 0.0 | traverse (rolling/hysteresis) resistance, both rotational and translational halves | 2026-08-05 |
| `D_RIM_MM` | 0.0 | compliant-rim contact patch | 2026-08-05 |
| `LOAD_TRANSFER` | 0 | constraint-derived normal force | 2026-08-05 |
| `SURFACE_CONSTRAINT` | 0 | exact constrained radial dynamics | 2026-08-05 |

Plus one value change that rides with them: `K_DRAG_RESID` 6.0e-4 → the
analytic 7.07e-5, valid only once `C_ROLL > 0` carries the decay.

---

## 2. THE BLOCKER — the pocket park (Phase P)

**Measured, all five flags on, canonical rip at 8000 rpm:** needle and ball
travel **0.1 m in 60 s**, with peak speed stuck at the 446 mm/s launch value.
They never accelerate at all. The flat bit runs 12.8 m in the same stadium.

This is the bistability first seen in
`handoffs/2026-08-05-slope-contact-frame-measurements.md` §3 and again in
Phase 1 §5: near the centre the top settles to ~20° of lean, the lean azimuth
precesses, the drive direction rotates with it, and net travel averages to
nothing. Out on the dish the gyroscope holds it upright and it drives without
limit. The settled pocket lean matches `0.57*atan(r_flat/com_h)` = 21.3°.

**Why it is now the top item.** Every other route out of it has been closed:

* it is not a wall problem — Phase 2 gave the stadium a real boundary and
  changed this by nothing;
* it is not an alignment problem — §7.1;
* it is not a stadium-size problem — a bigger arena measured *worse*
  (§7.4);
* it is not a tip-geometry measurement problem — the audit is done
  (`slope-contact-frame-measurements.md` §5) and `tip_r_flat_mm` is right to
  within 9%.

**What it plausibly is, unverified:** the drive direction is set by the lean
azimuth, and the lean azimuth precesses at a rate the *drive itself* does not
track. A physically-grounded fix has to make the contact point's azimuth
follow something that stays coherent over an orbit. Candidate framings, none
yet tested:

1. The precession is real, and the missing piece is that a precessing
   contact should trace a small circle whose *centre* drifts — i.e. the
   averaged force is not zero, it is second-order and currently being
   integrated away by the substep structure.
2. `LEAN_TOPPLE_RAD` / the settled-lean equilibrium is wrong at low speed and
   the top should not reach 20° in the pocket at all.
3. The pocket is genuinely a stable attractor in reality too, and what is
   missing is the *rattle* (Phase 4) breaking it — in which case Phase 4
   moves ahead of this.

**Three more things measured 2026-08-05 while sizing the reference stadium
(§8), all of which tighten the diagnosis:**

* **It is independent of stadium geometry.** Needle and ball travel *exactly*
  0.07 m whether the zone outside the ridge sits level with the crest or 24 mm
  below it. They never reach the geometry, so no amount of shaping can touch
  them.
* **It is independent of the launch.** Tripling the rip speed (300 → 900 mm/s)
  moves needle from 0.13 m to 0.31 m. It is a genuine attractor, not a
  question of putting in enough energy.
* **It is erratic in rpm for the one tip that does escape.** In the same
  stadium the flat bit runs 9.9 m at 8000 rpm but only 1.8 m at 14000 and
  1.7 m at 20000. Whether a top falls into the basin is close to a coin flip
  with respect to spin — which is the sharpest statement of the problem so
  far, and is not behaviour any real top has.

**Gate shape when it is attempted:** needle and ball must travel a
non-trivial multiple of their launch-radius over their life in the shipping
stadium; the archetype ordering (flat > ball > needle in path length, needle >
ball > flat in spin life) must survive; and path length must vary
*monotonically* with rpm rather than jumping around. All three are ratios or
orderings, so all three are gateable without absolute calibration.

---

## 3. Phase F — the flip

The five flags above plus `K_DRAG_RESID` turned on together, once.

**Sized in Phase 1 §6** against the full suite (with `LOAD_TRANSFER` alone;
the other flags change the same observables so the set is not additive):
four root re-anchors plus three umbrella cascades.

| gate | criterion | why it moves |
|---|---|---|
| `score_stadium.py` | 3 | gates `K_SURF_TILT` as load-bearing; the flags retire it. Must be **replaced**, not retuned — `score_alignment.py` crit 3/4 is its successor. |
| `score_wall.py` | 6 | load transfer changes the pivot torque during a strike; needs re-measuring. |
| `score_drive.py` | 7 | point-anchoring life ratio 1.92 vs a 2.0 bound — a genuine re-anchor with a measured base. |
| `score_quake.py` | 4 | the quake drain's expected payment shifts with N. |
| `score_airtime.py` 7, `score_box_stadium.py` 5, `score_quake.py` 6 | umbrellas | pure cascade. |

**Do not flip before Phase P.** Re-anchoring the gates against a model where
two of three tip archetypes never move would bake the pocket park into the
acceptance criteria — precisely the mistake
`handoffs/2026-08-05-phase-a-landed-and-next-steps.md` warns about ("its
input is currently collapsed, so any fit made now is fitted to the bug").

Phase 2 did change one thing about this decision: the blocker named in Phase
1 §6 was "a flat bit rings out in 1.8 s, and that is a drive-ceiling problem
rather than a stadium-size one." That is no longer true. With a wall band the
flat bit runs 19.5 s and dies of spin. The remaining blocker is Phase P alone.

---

## 4. Phase 3 — recoil from geometry

**Blocked on F by design.** `E_RESTITUTION`, `K_LOBE_REST`, `K_LOBE_SPIN`,
`K_COLLISION_LEVER_FRAC` and spin-steal (`K_STEAL_LEVER_MM`, `K_STEAL_EFF`)
are all phenomenological. Contact is a single point on a 2D contour at an
assumed height — `K_COLLISION_LEVER_FRAC` is literally "how far above COM
does a side impact land", as a fraction.

**Rooting it:** read contact height from the mesh — where blade material
actually sits in z — so the lever arm and the off-axis knock come from
geometry. This depends on the `r_theta` height-variation work in §5.3, which
is the cross-cutting item that feeds it.

**Evidence needed:** what a hard hit looks like — rough knockback distance,
how much rpm each side loses, and how often a hit genuinely knocks a top
off-axis versus just shoving it (a fraction is enough: "maybe one hit in
five").

---

## 5. The rest

### 5.1 Phase 4 — vertical contact for real, and the rattle

`K_VKICK`, `K_VKICK_WALL`, `K_LAND_REST`, `V_LAND_STOP_MM_S` are all
self-declared uncalibrated placeholders, and the kick is `contour_slope × |J|`
rather than a real 3D contact normal. Collision detection is deliberately
height-agnostic. The spinning-coin rattle has never been built.

**Rooting it:** a genuine 3D contact normal makes the vertical component of
an impulse fall out instead of being a separate term, and the rattle becomes
emergent.

**Priority changed by Phase 2.** Phase 1 §4 argued the rattle was *needed* to
lower the drive's effective contact offset `a_c`, because no stadium could
contain `a_c*omega`. §7.3 removed that argument — the stadium can. So the
rattle is now wanted because the owner observed it, not because the physics is
stuck without it. It may still leapfrog Phase 3 if §2's third framing (the
rattle is what breaks the pocket park) turns out to be right.

**Evidence needed:** do tops visibly leave the ground, and roughly how
high/long? Does the rattle read as buzz-in-place or as travel?

### 5.2 Phase 5 — calibration rig

**Blocked on F.** After the above there are about five genuinely free
physical constants left: `MU_TIP_SCALE`, `A_PATCH_MAX_MM`, `C_ROLL`,
`D_RIM_MM`, `K_DRAG_RESID`. That is a tractable fit, and the
`arc-calibration` sibling repo already has the trial-trajectory contract for
it.

### 5.3 Phase X — measurement hygiene in `analyze.py`

Independent of everything else; do it any time.

* **`tip_r_curv_mm` is a flare fit, not contact curvature.** Measured off
  PagodaCalm's real bit: true near-tip curvature ~400 mm, edge fillet ~1.75
  mm, reported value 8.56 mm (a 2 mm sagitta averaging flat + fillet +
  flare). Harmless for flat tips, which never leave the facet regime, but it
  *is* the contact geometry for ball and round tips — most of the corpus, and
  two of the three archetypes stuck in §2's pocket park. Re-derive it as a
  local circle fit near the flat's outer edge.
* **`r_theta` is a single band-limited envelope with no height variation**, so
  contact is 2D. This is the prerequisite for Phase 3.
* **Material is inferred from filename keywords.** Documented and deliberate;
  listed here so it is not rediscovered as a bug.

---

## 6. Evidence requests, in priority order

What has converted into gate criteria so far is **ratios, counts, and yes/no
observations** — "20-45 s on a balanced combo" and "flat should flower,
needle and ball shouldn't" both became criteria directly. Absolutes need a
calibration rig; ratios don't.

1. ~~**Stadium dimensions**~~ — **ANSWERED 2026-08-05.** See §8. One yes/no
   follow-up remains and it is the highest-value question on this list:
   **outside the ridge, is the surface level with the ridge crest, or does it
   sit lower?** Measured, that single bit swings the flat bit's path length
   from 1.3 m to 9.9 m (§8.3). Depth turned out *not* to matter (§8.2), so it
   is no longer being asked for.
2. **The return rail** (unblocks 2c). Does a top come off the rail *faster*
   than it went on, or just pointed differently? Yes/no picks the model.
   (The reference photo shows the ridge is toothed on its inner face, so the
   rail and the ridge appear to be the same structure — worth confirming.)
3. **The rattle** (§5.1, and possibly §2). Does a flat bit visibly rattle
   while it runs — buzz-in-place, or travel? Do tops visibly leave the ground?
4. **Floor friction** (§5.2, and it bears on whether §2's drive ceiling is
   `a_c` or `μ`). Roughly how much slower is a top on a scuffed/grippy
   stadium than a slick one? A ratio is enough.
5. **Hard hits** (§4). Rough knockback distance, rpm lost per side, and how
   often a hit genuinely knocks a top off-axis versus just shoving it.
6. **Do needle and ball actually travel?** (§2, and it decides whether the
   pocket park is a bug or reality). In a real stadium, does a needle bit
   wander, or does it genuinely sit near where it lands? This one observation
   would settle whether Phase P is a fix or a re-gating.

---

## 7. Falsification graveyard — do not re-derive

### 7.1 The spin axis does NOT align with the local surface

`K_SURF_TILT = 0.95` asserted the axis tracks 0.95× the local surface tilt.
Measured on a constant-slope cone bench, the real ratio is
`theta/beta ~ h*N/(I3*w*Omega_orbit)` = **0.0194 at 8000 rpm** — the assertion
overstates it **49×** — and it halves for every doubling of spin. Load
transfer moves it 25%; ~6000% would be needed. **A top at battle rpm on a
bank genuinely stays world-vertical.** `contact_tilt_factor` is retired, not
retuned. Gated: `score_alignment.py` crit 4.

### 7.2 The flower is NOT blocked on alignment

The dish's own epicyclic dynamics already draws a 2.32-petal rosette at
excursion 1.42, at the apsidal ratio `sqrt(3 + BOWL_PROFILE_EXP)` = 2.35 its
potential predicts — invariant to the launch (the launch sets the excursion,
the dish sets the petals). What erases it is the **in-plane force budget**:
traverse resistance at `C_ROLL = 0.085` is a Coulomb brake of 833 mm/s², 61%
of the dish's entire restoring acceleration, and alone collapses excursion
1.209 → 1.000; the rim wheel drive then pumps the orbit to the boundary.
Re-confirmed after Phase 2 with a real wall present: dish alone gives
excursion 3.313 over 22 apoapses, the full budget flattens it to 1.000.
Gated: `score_alignment.py` crit 6.

The predecessor's "18 stadium geometries never exceed excursion 1.04" was
measuring the drive, not the dish.

### 7.3 `sin(b)cos(b) <= 0.5` does NOT cap containment

This one routed the whole initiative for two sessions. The old model's
circular-orbit balance was `v^2/r = g*sin(b)cos(b)`, capped at `g/2` for any
slope, which produced "containing the 3.6 m/s drive ceiling needs a 1.9 m
stadium, so it is a drive-model problem rather than a stadium one" in **both**
predecessor handoffs.

That cap was an artefact of a **missing surface-constraint factor**, not
physics. The exact balance is the textbook banked turn `v^2/r = g*tan(beta)`,
which is unbounded. The old model is not merely low but **non-monotone** —
measured at r=175 in a 200 mm arena it peaks at 964 mm/s near 45° and *falls*
to 561 at 84°, while the exact constraint climbs 907 → 1829 → 2843 → 4006
mm/s. A near-vertical wall is a wall of death. Gated:
`score_stadium_geometry.py` crit 4.

### 7.4 A bigger stadium is NOT better

Measured with all five flags on: an `R_OUT` 280 / `R_BOWL` 200 / slope-0.6
arena rings out at 5.0 s where an `R_OUT` 210 arena holds for 19.5 s — the
steeper, wider dish accelerates the top harder than the wall absorbs. Zone
sizing has interior optima; it is not a "make it bigger" knob. This is why
2b waits for real dimensions instead of being guessed at.

### 7.5 Three things already ruled out for the drive ceiling

From `handoffs/2026-08-05-slope-contact-frame-measurements.md` §4, kept here
so they are not retried:

* **Contensou cannot produce rpm-dependent burnout at rim contact** — the
  lubrication factor reduces to a constant, independent of rpm.
* **A compliant contact offset does not rescue it** — a hard plastic tip on a
  hard floor under 0.44 N indents on the order of 10 nm. The rigid rim is the
  right model.
* **Raising `WALL_CLIMB_MM_S` changes nothing** — the strike does fire; the
  top left because past `R_BOWL` there was no restoring force at all.

---

## 8. Reference stadium sizing (owner-supplied, 2026-08-05)

Dimensions supplied by the owner for a real commercial stadium of the class
Arc is approximating. Recorded here as **derived numbers only** — no product,
line or feature names, same treatment as the Tier-0 calibration table
(see the zero-bundled-designs invariant in `CLAUDE.md`).

### 8.1 The mapping

| supplied | mm | maps to |
|---|---|---|
| play-area diameter 365 | **r = 182.5** | `R_OUT_MM` — the ring-out boundary |
| ridge diameter 210 | **r = 105** | `R_BOWL_MM` — the central bowl rim *is* the ridge crest |
| overall 430 x 440 | — | outer casing incl. the two exit pockets (120 and 190 long); outside the play area, not modelled |
| bowl depth | **not supplied** | see 8.2 — turned out not to matter |

**The headline for sizing:** the shipped arena's overall radius is already
almost exactly right — 180 vs 182.5 — but the **zone proportions are badly
wrong**. Shipped is a 160 mm dish with a 20 mm strip outside it (11% of the
play area outside the bowl). The reference is a 105 mm dish with a 77 mm outer
zone (**67% of the play radius, and 67% of the play *area*, outside the
bowl**). Arc has been simulating a stadium that is nearly all bowl.

### 8.2 Bowl depth is not load-bearing — stop asking for it

Swept 8 / 15 / 25 / 40 mm of bowl depth at fixed radii. The flat bit's life
changes by **4%** (38.2 → 36.8 s) and every qualitative outcome is identical;
needle and ball are pocket-parked at every depth. Depth sets peak speed
(537 → 1182 mm/s) and nothing else that matters yet. **15 mm** (a 27° rim
slope, `BOWL_WALL_SLOPE` 0.50 at `BOWL_PROFILE_EXP` 2.5) is a reasonable
placeholder and does not need measuring.

### 8.3 What DOES matter: is the outer zone below the ridge crest?

The current three-zone model rises monotonically. A *ridge* is a crest — the
surface goes back down outside it — which is representable as a **negative**
`WALL_LEDGE_SLOPE` (`surface_radial_accel` handles `z' < 0` correctly; the
tuning-panel range 0-0.5 does not reach it, so this is a params-level config
for now).

Measured, bowl depth 15 mm, 81° wall, flat bit at 8000 rpm:

| outer zone vs crest | flat-bit path | peak speed |
|---|---|---|
| level (`WALL_LEDGE_SLOPE` 0.0) | 1.3 m | 721 mm/s |
| 3.0 mm below (−0.05) | 1.3 m | 718 mm/s |
| **7.2 mm below (−0.12)** | **9.9 m** | **2469 mm/s** |

A 7 mm difference in one number is worth **7.6x** in how much of the stadium a
top actually uses. This is the single highest-value observation still
outstanding, and it is a yes/no (§6.1).

### 8.4 A candidate config, and why it is NOT the new default

```
R_BOWL_MM        105.0      BOWL_WALL_SLOPE   0.50   (15 mm deep, 27 deg rim)
R_WALL_MM        165.0      BOWL_PROFILE_EXP  2.5
R_OUT_MM         182.5      WALL_LEDGE_SLOPE -0.12   (ridge crest, 7.2 mm drop)
                            WALL_RIM_SLOPE    6.0    (81 deg)
                            WALL_PROFILE_EXP  2.0
                            K_WALL            0.0    (geometry, not a spring)
```

Wall steepness was chosen by measurement, not taste: at `WALL_RIM_SLOPE` 0.5
the flat bit rings out at 8000 rpm; at 2.0 it holds 8000 but not 14000; at
**6.0 it contains 3000-20000 rpm** with no spring at all. 12.0 is
indistinguishable from 6.0, so 6.0 is the knee.

**This stays a documented candidate rather than the shipped default**, for one
reason: it cannot be validated. In this config needle and ball never leave the
pocket at any rpm, and the flat bit's path length jumps 9.9 → 1.8 → 1.7 m
across 8000 / 14000 / 20000 rpm. Two of three archetypes are inert and the
third is erratic, so there is no behavioural signal to size against. Changing
the defaults would also re-anchor several gates against exactly that.

**Sequence: fix Phase P, then adopt this sizing, then flip (§3).** The sizing
is ready and waiting on P, not on more measurement.

---

## 9. Things that are true and easy to forget

* **Rim contact is CORRECT.** Owner playtest testimony (mem.db
  `research/arc-flat-bit-real-behaviour`): a real flat bit does not sit flush
  and sleep; it rides its rim and jitters like a spinning coin. Do not "fix"
  the sim by making tops sleep flush — that was a wrong turn once already,
  and it produced the right spin-life number by the wrong mechanism.
* **Ringing out is correct for a flat bit** in a small stadium. Owner: "ball
  and needle would be fine, but flat would absolutely run around the bowl and
  climb out."
* **Spin life on a well-balanced combo is 20-45 s** (owner's own testing).
  The earlier ~77 s figure is not the comparison for a top that is actually
  running.
* **The flower is an acceptance measure, not a metaphor.** An attack bit
  should trace a triquetra. `telemetry.rosette()` reports it; excursion ≥ 1.25
  with 2-5 petals is the bar.
* **Every staged mechanism is default-off and bit-identical at defaults.**
  Any new one should be too — it is what has let 19 gates stay green through
  five landings of genuinely new physics.
