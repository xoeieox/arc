# Arc physics roadmap — rooting the handwaved parts

**Living document.** Started 2026-08-05 from the owner's dependency-ordered
roadmap; edited after each phase lands. **Amend it in place** — move items
between sections, rewrite estimates, and record falsifications in §7 rather
than deleting them. The point is that a fresh session can read this one file
and know what is true, what is next, and what has already been tried and
failed.

**Last edited:** 2026-08-12, after a major owner-evidence drop closing four of
six §6 requests. Two consequences that outrank everything else: the §2 blocker
is now **confirmed against reality** (real tops fly across the stadium, strike
the perimeter wall and fall back into play), and **the return rail is out of
scope** by owner decision (§6.2) — so it is no longer the answer to the
outer-band park. Previous edit 2026-08-06, after Phase P.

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
| **2c — the return rail** | **BUILT 2026-08-06, then RULED OUT OF SCOPE by the owner 2026-08-12** on IP-caution grounds (§6.2). Code stays, `RAIL_R_MM = 0.0`, never shipped-on, never named in shipped copy. **It is no longer the answer to the outer-band park** — that reopens, see §2. | `score_pocket.py` crit 2 (kept; gates the mechanism, not its shipping) |
| **P — the pocket park** | **LANDED** 2026-08-06 (diagnosis + first-stage fix). Mechanism measured: zero-slip rolling-cone whirl + the floor-side traverse brake overcharge. `C_ROLL_T` split (staged 0.005) + the rail break it: ball 0.83 → 0.00 parked-while-spinning, flat runs 14-19 m with owner-band lives, needle correctly anchors the centre. Residual (flower, >8k rail regime) moves to Phase 4 — see §2. | `score_pocket.py` 7/7 |
| **F — the flip** *(see §3)* | **NOT STARTED.** Now seven staged values, one re-anchor job. Gates Phase 3 and 5. | — |
| **3 — recoil from geometry** | **NOT STARTED**, blocked on F by design. | — |
| **4 — vertical contact + the rattle** | **PROMOTED — now the blocker (§2).** First deliverable is the airborne-wall interaction, then the rattle. | — |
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
| `C_ROLL_T` | −1.0 (= legacy `C_ROLL`) | SPLIT floor-side traverse coefficient; staged value 0.005 | 2026-08-06 |
| `RAIL_R_MM` | 0.0 | the return-rail gear band at the boundary wall; candidate 170.0 | 2026-08-06 |

Plus one value change that rides with them: `K_DRAG_RESID` 6.0e-4 → the
analytic 7.07e-5, valid only once `C_ROLL > 0` carries the decay. The gate
configs also raise `WALL_RIM_SLOPE` 6.0 → 12.0 with the rail on (banked
containment for the 8000 rpm mesh speed — §8.4 note).

---

## 2. THE BLOCKER — the airborne-wall gap (Phase 4, first deliverable)

**Phase P landed 2026-08-06** (`score_pocket.py` 7/7; handoff
`2026-08-06-phase-p-pocket-park-and-rail.md`). The measured mechanism, which
replaces every prior framing of the pocket park:

* **The park state is a zero-slip rolling cone** (Euler-disk family). Slip
  collapses to 2-3 mm/s while spin is still thousands of rpm; the lean
  azimuth whirls at a rate ∝ spin (confirmed via its aliasing signature);
  every Coulomb term is silent at rolling; the drive whirls with the cone
  and nets zero. This is real, persistent physics — not an integration
  artefact (framing 1 refuted as stated), and not a lean-equilibrium bug
  (framing 2 refuted: ball parks at 2.5°, needle at 1°; only flat holds its
  correct 20.9° rim lean). Framing 3 was right in spirit: the state is a
  genuine attractor and something external must break it.
* **The floor-side traverse brake was the other half**: charging translation
  at the tip-side 0.085 = an 833 mm/s² Coulomb brake killing every orbit in
  ~0.5 s. Split off as `C_ROLL_T` (staged 0.005).
* **In the reference stadium the park spot is the outer-band trough**
  (r≈167.5) — exactly where the real stadium's rail lives. The rail (2c,
  built same day) breaks it: ball 0.83 → 0.00 parked-while-spinning frames,
  27 m rail ride, honest sleep_out at 22.4 s. The centre-pocket park for
  needle/ball is CORRECT stamina behaviour and stays.

**Amended 2026-08-12 by owner evidence.** Two changes to the above. First, the
rail is **out of scope** (§6.2), so the outer-band park no longer has a shipped
answer — but before building a replacement, measure whether the trough even
survives the corrected stadium topology (crest at r=105 with the zone outside it
draining outward, §6.1), because the r≈167.5 trough may be an artefact of the
monotone-rising config. Second, and more important, the blocker below is now
**confirmed against reality**: real tops *are* hit across the stadium, *do*
strike the walls surrounding the floor, and *do* rebound and fall back into play
(§9). The fix is not merely "stop bodies escaping mid-air" — the rebound-and-
return path is itself the behaviour to reproduce.

**What blocks everything now: airborne bodies ignore the wall.** Traced
frame-by-frame: a fast body comes off the wall-band crest, the surface drops
away, `z` jumps to +130 mm, and it crosses `R_OUT` ballistically — the
out-of-bounds check is height-agnostic and the wall surface does not exist
mid-flight. Consequences, all measured 2026-08-06:

* every rail dash above ~8000 rpm ejects ballistically (the mesh speed
  exceeds banked containment — a real wall would catch it);
* the quake-hop/rattle experiment cannot run in the reference stadium
  (every hop near the band flies out);
* any future energetic mechanism (vkicks, wall-adjacent collisions) hits
  the same ceiling.

**Phase 4's first deliverable is therefore airborne-vs-wall interaction**: a
ballistic body inside `R_OUT` whose arc intersects the wall band strikes it;
ring-out requires actually clearing the wall's height. After that, the
rattle — which remains the candidate mechanism for the flower (§6.3, §7).

**Gate shape when attempted:** ring-out-while-airborne only above wall
height (closed-form clearance bench); a rail dash at 14k/20k rpm stays in or
exits through honest, explainable channels; the quake bit's stadium
behaviour becomes testable; existing airtime/wall gates stay green.

## 3. Phase F — the flip

The seven staged values above (five 2026-08-05 flags + `C_ROLL_T` + `RAIL_R_MM`) plus `K_DRAG_RESID`, turned on together, once.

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

**Do not flip before Phase 4's airborne-wall deliverable.** Phase P cleared
the old blocker (two of three archetypes never moving); the remaining one is
§2's gap — re-anchoring against a model where every fast body can fly over
the boundary would bake that artefact into the acceptance criteria. The rail
also only has its 8000 rpm anchor until then.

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

~~**Evidence needed:** what a hard hit looks like~~ — **SUPPLIED 2026-08-12**,
see §6.5 and §9.

**Measured 2026-08-12: off-axis recovery already costs rpm, and the effect is
strongly tip-dependent.** Bench: identical launch into the reference stadium,
all seven staged flags on, only `lean_deg` varied; spin lost over the first 6 s
compared against the upright control.

| tip | lean 10° | lean 25° | recovers? |
|---|---|---|---|
| needle | +31 rpm | +30 rpm | no — holds 24.8° → 24.2° |
| ball | +255 rpm | +415 rpm | yes — 24.5° → 16.9° |
| flat | +3685 rpm | +1157 rpm | yes — 24.0° → 8.2° |

So the owner's "a top knocked off-axis eats rpm getting back upright" is
**already emergent**, not a mechanism that needs building — Phase 3's job is to
*gate* it, not create it. Three observations for whoever writes that gate:

* **The needle does not right itself**, it holds its tilt and pays almost
  nothing. That matches the owner's phrasing ("moves in circles *unless it can
  right itself*") but should be checked against real needle behaviour before
  being gated as correct.
* **The flat's cost is non-monotone** — 10° costs 3.2× what 25° costs. That is
  suspicious and wants explaining before it is gated; likely the shallow-tilt
  case is being captured into a different contact regime rather than recovering.
* **A 40° launch dies `topple` at t=0.00** for every tip. Whether that is a real
  stability limit or a launch-validation artefact is untested.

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

**Priority changed again by Phase P (2026-08-06): this phase is now the
blocker**, and its first deliverable is the airborne-wall interaction (§2),
BEFORE the rattle — the rail's full rpm range, the quake bit's stadium
behaviour, and the flower all queue behind that gap. The rattle then follows
as the flower's remaining candidate mechanism (drive-direction
intermittency) and as the anti-flush mechanism for flat regions.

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

1. ~~**Stadium dimensions**~~ — **ANSWERED 2026-08-05 (sizing) and 2026-08-12
   (the crest question).** See §8. The outstanding yes/no is closed: the crest
   *is* the raised lip at the bowl rim, and **the outer zone sits BELOW it** —
   "the outside slope is a gentle slope [up] to that crest". That is the
   favourable branch of §8.3 (negative `WALL_LEDGE_SLOPE`; 9.9 m flat-bit path
   vs 1.3 m level, **7.6x**). The sign is settled; the *magnitude* of the drop
   is not, and a **3D scan of a reference stadium is coming** which will supply
   it along with the lip's rounding. Depth turned out not to matter (§8.2).
2. ~~**The return rail**~~ — **OUT OF SCOPE, owner decision 2026-08-12.** The
   mechanism was researched and built (2c, `score_pocket.py` crit 2) but the
   owner has ruled out recreating it on IP-caution grounds. **Disposition:** the
   code stays, `RAIL_R_MM = 0.0` (bit-identical off), never enabled in shipped
   defaults, never named in shipped code or copy. **Consequence for the
   roadmap:** the rail is no longer the answer to the outer-band park, so that
   park needs a different one. ~~*Hypothesis:* the trough is an artefact of the
   monotone-rising config and may not exist under the real topology.~~
   **FALSIFIED the same day by measuring the surface** — see §7.8. The trough is
   a real local basin *created by* the topology item 1 just confirmed, and it is
   almost certainly why the real product puts a rail exactly there. The current
   best candidate to replace it is Phase 4's wall rebound (§2), not a new
   mechanism.
3. ~~**The rattle**~~ — **ANSWERED 2026-08-12, and it redirects §5.1.** A flat
   bit rattles **on level ground**, when the top is balanced enough to sit
   relatively still; the frequency is high and scales with rpm and balance. **In
   a stadium it does not**: the surfaces are sloped enough that it rides its
   edge almost exclusively and is always moving. So the rattle is not a
   stadium-condition phenomenon and **cannot be the flower's mechanism** — see
   §7.7. It remains real physics worth having for flat/level regions, but it
   drops out of the flower's critical path.
4. **Floor friction** — **asked, no ratio available.** The effect is real and
   the owner is confident of it (clean vs dusty, new vs worn/scuffed) but has no
   number. Stays a free constant for the Phase 5 fit (`MU_TIP_SCALE`); do not
   re-ask, measure it in the rig instead.
5. ~~**Hard hits**~~ — **ANSWERED 2026-08-12**, richly, and one part of the
   answer confirms §2's blocker against reality. See §9 for the five facts it
   established; the load-bearing ones are that knockback reach is
   **rpm-dependent** (at high rpm tops are hit across the stadium into the
   perimeter walls, rebound, and fall back into play; once rpm calms, hits
   recoil within bounds without reaching the walls), that hard hits are common
   **even on relatively smooth blades**, and that **off-axis recovery costs
   rpm** — a top knocked off-axis enters a recovery posture and eats spin
   getting back upright. That last one is directly gateable and is Phase 3's
   best criterion.
6. ~~**Do needle and ball actually travel?**~~ — **ANSWERED 2026-08-12, and the
   answer is two-sided, not "the park is correct".** The controlling variable is
   **launch tilt** — the DOF Phase 1 landed on 2026-08-05, independently named
   by the owner as the thing that decides the outcome. Observed:
   * both travel a bit initially, on whatever motion the launch imparts;
   * **needle** stabilizes and stays upright *if not knocked off-axis*; once off
     axis it precesses and travels in small circles, and moves in circles until
     it either rights itself and stays put or dies;
   * **ball travels more than needle**, and depends on initial tilt: launched
     level it can sit centre like a needle; launched tilted it calms down but
     keeps a **slow circle around the bowl centre**.

   So the centre-pocket park is correct **for a level launch** and wrong for a
   tilted one. That is a far stronger criterion than the one-sided "the park is
   correct" currently gated in `score_pocket.py` crit 4, and it wants the launch
   attitude DOF wired into that gate.

   **Measured against the sim the same day** (reference stadium, all seven flags
   on, rail off, 8000 rpm, gentle near-centre launch, 45 s):

   | run | path | r_mean | v_mean |
   |---|---|---|---|
   | needle level | 2.50 m | 18.5 mm | 50 mm/s |
   | needle tilted 20° | 1.09 m | 51.5 mm | 23 mm/s |
   | ball level | 1.31 m | **166.7 mm** | 10 mm/s |
   | ball tilted 20° | 6.21 m | 40.6 mm | 129 mm/s |

   * **Ball tilted → slow circle about the centre: CONFIRMED**, and cleanly —
     r_mean 40.6 mm at 129 mm/s, exactly the described behaviour.
   * **Ball level → sits centre: MISS, and it is the §7.8 basin.** It drifts out
     and parks at the wall base for the rest of the run. This is now the
     clearest reproduction of the reopened outer-band park.
   * **Needle**: circles near the centre in both cases, tighter when level.
     Directionally reasonable, but not "stays put".
   * **Methodology warning for whoever gates this:** azimuth advance about the
     arena centre is a *bad* discriminator here — near the centre a body
     sweeping millimetres racks up revolutions, so "circles tightly in place"
     and "orbits the bowl" score alike. Use the radius of the circle walked plus
     the drift of its centre, not revolutions about the origin.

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

### 7.5 The pocket-park whirl is NOT an integration artefact, and cone
damping CANNOT come from hysteresis bookkeeping (2026-08-06)

The park state is a genuine zero-slip rolling cone — real, persistent
physics (real Euler disks whirl for tens of seconds). Two attempted fixes
are dead:

* **Locus-sweep traverse force** (charging the floor-side hysteresis on the
  contact-location velocity `v_com + d/dt r_c` instead of `v_com`): measured
  strictly worse (erratic mid-rpm ring-outs); at force-only it adds nothing
  over the plain coefficient split.
* **Rayleigh cone-damping torques** (floor-side `−c·N·n×(Mᵀu)` and a
  tip-side full-sweep `traverse_torque` generalization): the generalized
  force amplifies transverse torque by the contact Jacobian
  (`~1/sin(rel lean)`, unbounded near upright) beyond what bounded contact
  traction can exert — destabilizes low-rpm flat into instant ring-outs
  even with the Jacobian capped at its flush-angle value.

What actually breaks the whirl where it matters is the rail (outer band);
the centre-pocket whirl is correct stamina behaviour. Gated:
`score_pocket.py`.

### 7.6 Three things already ruled out for the drive ceiling

From `handoffs/2026-08-05-slope-contact-frame-measurements.md` §4, kept here
so they are not retried:

* **Contensou cannot produce rpm-dependent burnout at rim contact** — the
  lubrication factor reduces to a constant, independent of rpm.
* **A compliant contact offset does not rescue it** — a hard plastic tip on a
  hard floor under 0.44 N indents on the order of 10 nm. The rigid rim is the
  right model.
* **Raising `WALL_CLIMB_MM_S` changes nothing** — the strike does fire; the
  top left because past `R_BOWL` there was no restoring force at all.

### 7.7 The rattle is NOT the flower's mechanism (owner testimony, 2026-08-12)

**Basis: owner observation, not a measurement** — recorded here anyway because
it removes a mechanism from a critical path that two handoffs put it on.

Both §2 and §5.1 named the spinning-coin rattle as "the candidate mechanism for
the flower". It cannot be: the rattle is a **level-ground** phenomenon, occurring
when a balanced top sits relatively still, and **in a stadium it does not
happen** — the slope keeps a flat bit riding its edge and moving continuously.
A mechanism that does not occur under stadium conditions cannot draw a pattern
the top traces in the stadium.

The better candidate is now the one the owner described for needle and ball in
§6.6 and Phase 1 predicted independently: **a drive direction that rotates with
the top's own precession.** Small-scale it is the slow circle a tilted ball
walks around the bowl centre; the flower should be the same mechanism at orbit
scale. Phase 1 already established the other half — what *erases* the pattern is
the in-plane force budget (§7.2), not a missing pattern-generator.

The rattle stays worth building for flat/level regions and as the anti-flush
mechanism; it just is not blocking the flower.

### 7.8 The outer-band trough is NOT a config artefact — it is the topology

Recorded 2026-08-12, falsifying a hypothesis written the *same day* in §6.2
(labelled as a hypothesis, measured before anything was built on it).

The guess was that the r≈167 park spot was an artefact of the monotone-rising
reference config and would dissolve under the owner's real topology. The
opposite is true: **the real topology creates it.** Profiling the §8.4 reference
surface (which already carries the now-confirmed negative ledge):

| r mm | 0 | 105 | 165 | 182.5 |
|---|---|---|---|---|
| z mm | 0.00 | **15.00** (crest) | **7.80** (valley) | 76.40 (wall top) |

A crest at r=105 with the zone outside it sloping *down* to meet a steep wall
necessarily puts a **local minimum at the base of the wall** — here r=165,
z=7.80, walled off from the centre by the 7.2 mm crest. It is a genuine basin: a
body that ends up there cannot return to the bowl without climbing back over the
lip. Confirmed behaviourally in the same session — a ball launched *level* near
the centre drifts out and parks there at r_mean 166.7 mm, v_mean 10 mm/s, for
the rest of a 45 s run.

**This is very likely why the real product puts a rail exactly there.** The
valley is inherent to the shape; the rail is the mechanism that stops tops
settling in it. With the rail ruled out (§6.2), something else must do that job —
and the leading candidate is not a new mechanism but **Phase 4's wall rebound**:
the owner's "tops hit the walls, rebound and fall back into play" is precisely a
body being returned from the wall band over the crest with real speed. Test that
before designing anything bespoke.

**Open question for the incoming 3D scan:** does the real outer zone meet the
wall in a sharp valley, or is the transition rounded/filleted? The basin's depth
and sharpness decide how much rebound speed is needed to escape it.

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

**ANSWERED 2026-08-12: yes, it sits below.** The owner confirms the crest is the
bowl's raised lip (the feature that helps keep tops in the bowl) and that the
zone outside it is a gentle slope rising to meet it. So the sign is settled —
`WALL_LEDGE_SLOPE` is **negative**, the 9.9 m / 2469 mm/s branch below. The
magnitude of the drop is still unmeasured and is coming from a 3D scan. Note the
model puts a slope discontinuity at the crest where a real lip is rounded; the
scan will show whether that matters.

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

**Sequence (amended 2026-08-06): Phase 4's airborne-wall deliverable, then
adopt this sizing (with `WALL_RIM_SLOPE` revisited — the Phase P gate runs
this stadium at 12.0, not 6.0, because the rail's 8000 rpm mesh speed needs
the banked-turn ceiling `sqrt(12*g*r)` = 4.5 m/s; a real wall collision may
be the better answer than steeper banking), then flip (§3).**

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
* **The centre-pocket park for needle/ball is correct stamina behaviour**
  (owner: "ball and needle would be fine"; `score_pocket.py` crit 4 gates the
  needle as an anchor, not a wanderer). Do not "fix" it. The outer-band park
  was the bug, and the rail is its mechanism-level answer.
* **Every staged mechanism is default-off and bit-identical at defaults.**
  Any new one should be too — it is what has let 19 gates stay green through
  five landings of genuinely new physics.

### Added 2026-08-12 from the owner evidence drop

* **The crest is the bowl's raised lip, and the zone outside it sits lower**,
  sloping gently up to meet it. The lip is what helps keep tops in the bowl.
  Model-wise this is a negative `WALL_LEDGE_SLOPE` and it is the 7.6x branch
  (§8.3). A 3D scan is coming for the magnitude.
* **Airborne bodies striking the perimeter wall and falling back into play is
  REAL** — "tops will be hit across the stadium and impact the walls
  surrounding the stadium floor where they'll rebound and fall back into play".
  §2's blocker is a genuine bug measured against reality, not a modelling
  choice, and the rebound-and-return path is the behaviour to reproduce.
* **Knockback reach is rpm-dependent.** High rpm: hits carry tops across the
  stadium into the walls. Low rpm: hits recoil a top within stadium bounds
  without reaching the walls, and knockouts become less common but still happen
  on lucky geometry — *which side of which blade* contacts. That last clause
  supports contour-dependent collision and argues against averaging it away.
* **Hard hits are common even on relatively smooth-ish blades.** Knockback must
  not require lobes to be significant — bears directly on `K_LOBE_REST` /
  `K_LOBE_SPIN` being the dominant term.
* **Off-axis recovery costs rpm.** A hit often knocks a top off-axis into a
  recovery posture, and it *eats rpm* getting back to a stable upright. The sim
  has the transverse angular impulse (rigid-body port Phase 1c) and a righting
  torque; whether recovery actually drains spin is untested. Directly gateable,
  and the best criterion Phase 3 has.
* **Launch tilt is a first-class behavioural variable, not a detail.** It
  decides whether a ball parks centre or walks a slow circle (§6.6). Phase 1's
  launch attitude DOF is therefore load-bearing and belongs in the gates.
* **The rattle happens on level ground, not in the stadium** (§6.3, §7.7).
* **The return rail is out of scope** (§6.2). Built, gated, staying off.
