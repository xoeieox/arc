# Phase 2 — the stadium is geometry, and the containment ceiling was an artefact

**Date:** 2026-08-05
**Gate:** `sim/score_stadium_geometry.py` — 7/7 PASS + 4 self-tests.
**Predecessor:** `docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md`
(its §6 flip analysis still holds and is extended by §6 below).
**Read this before Phase 3.** It falsifies a number that both predecessor
handoffs used to route the whole initiative.

---

## 1. Headline

| roadmap claim | verdict |
|---|---|
| `K_WALL = 30` and `WALL_CLIMB = 300` are scaled to the pre-frame speed regime | **Confirmed** — and now moot on the containment path: with the wall as real geometry the spring is not what holds a top in. |
| `WALL_LEDGE_SLOPE = 0` makes everything past the dish a flat strip ending in a cliff | **Confirmed and fixed.** Three zones, one surface, `dish_slope`/`dish_height`/`dish_curvature` and `Arena.gd` all agreeing. |
| The wall should become a continuation of the same surface, so containment comes from the same normal-force-plus-friction path as the floor and ring-out is emergent overshoot | **Built and gated.** With `K_WALL = 0` — no spring anywhere — the measured escape threshold is the closed-form energy budget `sqrt(2*g*dh/(1+h'^2))` to **0.4%**. |
| *(both predecessor handoffs)* `sin(b)cos(b) <= 0.5` caps containment for ANY slope, so holding the 3.6 m/s drive ceiling needs a **1.9 m** stadium — it is a drive-model problem, not a stadium one | **FALSIFIED.** That cap was an artefact of a missing constraint factor. The real balance is the banked turn `v^2/r = g*tan(beta)`, which is unbounded. A **200 mm** arena with a steep wall band holds **4006 mm/s**. |

Everything ships **default-off**, same staging as `SLOPE_CONTACT_FRAME` /
`C_ROLL` / `D_RIM_MM` / `LOAD_TRANSFER`. Verified byte-identical to `9d7ea5c`
at defaults (trajectory hash: bowl/box x solo/two-body, plus the
frame+`C_ROLL`+`LOAD_TRANSFER` corner).

---

## 2. The actual bug: a constraint is not only a force

`battle.py` integrates position in the flat horizontal plane, so everything
the stadium does to in-plane motion has to arrive as an in-plane
acceleration. Step 2c supplied exactly one term — gravity's along-slope
component, projected horizontally:

```
a_r = -g*h'/(1 + h'^2)
```

That is the right *force*. But working the Lagrangian for a particle on the
surface of revolution `z = h(r)` (`T = m/2*[(1+h'^2)*rdot^2 + r^2*phidot^2]`,
`V = m*g*h`) gives

```
(1+h'^2)*rddot + h'*h''*rdot^2 - r*phidot^2 + g*h' = 0
  =>  rddot = [v_phi^2/r - g*h' - h'*h''*rdot^2] / (1 + h'^2)
```

**Two** terms were missing, both constraint effects rather than forces:

* the `(1+h'^2)` **effective mass** on radial motion. A body climbing a steep
  wall is mostly moving *vertically*; its horizontal coordinate barely
  advances. Dropping it let the centripetal term push outward at full strength
  against a gravity term that had already been divided by it.
* the **wall-curvature choke** `-h'*h''*rdot^2`. Radial speed carried into a
  surface that is bending upward is spent turning.

Both vanish identically at `h' = 0` (flat floor, box stadium, the bowl's exact
centre) and are a ~20% correction on the shallow centre dish, where
`1 + h'^2 <= 1.25`. On a steep wall they decide everything.

### Why that made the stadium look unfixable

Set `rdot = rddot = 0` for a steady circular orbit:

| model | balance | ceiling |
|---|---|---|
| old | `v^2/r = g*sin(b)cos(b)` | `sin*cos <= 1/2`, so `v_max = sqrt(g*r/2)` **for any slope** |
| exact | `v^2/r = g*tan(b)` | **unbounded** — a wall of death |

The old model's ceiling is not merely low, it is **non-monotone**: past 45
degrees a *steeper* wall contains *less*. That is the measurement behind "no
dish geometry fixes this" in
`2026-08-05-slope-contact-frame-measurements.md` §3, and behind "the drive
ceiling needs a 1.9 m stadium, so it is a drive-model problem" in
`2026-08-05-phase-1-normal-force-and-alignment.md` §4. Both conclusions were
sound *given* the model; the model was wrong.

Measured, binary-searched at `r = 175 mm` in a 200 mm arena (gate criterion 4):

| `WALL_RIM_SLOPE` (= tan of the wall angle) | 0.4 (22°) | 2.0 (63°) | 5.0 (79°) | 10.0 (84°) |
|---|---|---|---|---|
| old model holds | 849 | **964** | 745 | 561 mm/s |
| exact constraint holds | 907 | 1829 | 2843 | **4006** mm/s |

`a_c*omega` for PagodaCalm's measured 4.343 mm facet at 8000 rpm is 3639 mm/s.
**The drive ceiling is containable by geometry, in an arena the game already
has.**

---

## 3. The cross-check that makes this more than an assertion

Phase 1's `surface_load_factor` was derived the day before, from a different
equation (Newton projected on the surface normal), and gated separately. On
the banked orbit it returns

```
load = 1 + h'*(g*h')/g = 1 + h'^2
  =>  N = m*g*n_z*load = m*g*sqrt(1+h'^2) = m*g / cos(beta)
```

which is the textbook banked-turn normal force. Two formulas, neither fitted
to the other, agreeing on one classical result to **1.4e-16** (criterion 3).

Criterion 1 is the other leg: the engine's Cartesian trajectory is compared
against an independent RK4 integration of the polar Lagrangian EOM, from an
*eccentric* initial condition (a circular one multiplies the curvature term by
zero and would pass without exercising it). Worst relative error **4.2e-3**
over 151 samples.

---

## 4. What landed

| change | file | default |
|---|---|---|
| `dish_slope`/`dish_height`/`dish_curvature` — three zones (dish / apron / boundary wall band) | `battle.py` | `WALL_RIM_SLOPE == WALL_LEDGE_SLOPE` collapses the band, bit-identical |
| `surface_radial_accel(r, rdot, v_phi, params)` — the exact constrained radial dynamics | `battle.py` | `SURFACE_CONSTRAINT = 0` (off) |
| surface substep gate in `frame_n_sub` (§5) | `battle.py` | inert while the constraint is off |
| `WALL_RIM_SLOPE`, `WALL_PROFILE_EXP` | `params.py`, `tuning.py` | 50 dials (was 48) |
| `SURFACE_CONSTRAINT`, `SURF_CURV_MAX_PER_SUB`, `N_SUB_SURF_MAX` | `params.py` | last two blocklisted from tuning (solver stability) |
| `bowl_height` — term-for-term port of the three-zone surface, two-segment tessellation | `Arena.gd` | unchanged at defaults |
| `sim/score_stadium_geometry.py`, `docs/stadium-geometry-acceptance-criteria.md` | new | 7/7 |

**A rendering bug fixed on the way:** `Arena.gd::bowl_height` clamped `r` to
`R_BOWL` and drew a flat strip outside regardless of `WALL_LEDGE_SLOPE`, so
the drawn surface silently diverged from the simulated one for *any*
sloped-apron config. It is now the same function.

---

## 5. The surface substep gate — a real cost this phase discovered

The exact constraint terms are **velocity-dependent**, so unlike the old
position-only pull (which semi-implicit Euler integrates symplectically —
measured energy drift 4e-4 over 4 s) they carry genuine first-order energy
error, scaling with how fast the surface bends underneath the body. On an
83-degree wall band, 4 s bench:

| substep control | energy drift |
|---|---|
| spin gate alone (`dt_sub` = 2.08e-4 s) | **-14.2%** |
| `SURF_CURV_MAX_PER_SUB = 0.003` | -5.8% |
| `SURF_CURV_MAX_PER_SUB = 0.001` (shipped) | **-2.1%** |
| `0.0005` | -2.7% — no further gain |

`frame_n_sub` gained a third gate alongside spin and contact, bounding
`|z''*rdot| * dt_sub`. Active **only** with `SURFACE_CONSTRAINT` on: with it
off there is no `z''` in the dynamics, so the gate would be refining against a
stiffness that is not there, and defaults stay bit-identical.

The error is always a **loss** — the integrator dissipates, it never
manufactures energy — and the cost is 2.3x substeps on the wall band and
**nothing** on the shipping stadium, where the spin gate is already binding
(1.4 s for a 20 s solo either way).

Worth carrying into Phase 4: a steep wall is the stiffest thing in this
engine, and anything that makes contact stiffer (a real 3D contact normal, the
rattle) will meet the same first-order wall.

---

## 6. Sizing the flip — now five flags, still one job

Phase 1's §6 recommendation stands and gets stronger: `SLOPE_CONTACT_FRAME`,
`C_ROLL`, `D_RIM_MM`, `LOAD_TRANSFER` and now `SURFACE_CONSTRAINT` are all
staged off, all from the same initiative, and all change the same observables.
Four root re-anchors plus three umbrella cascades were sized in Phase 1's §6;
re-anchoring once for the whole set is one job.

**What Phase 2 changes about that decision:** Phase 1's §6 named the blocker
as "with the frame on, a flat bit rings out of the shipping stadium in 1.8 s,
and that is a drive-ceiling problem rather than a stadium-size one." That is
no longer true. The drive ceiling is containable by a wall band, so the
stadium *is* an available answer, and the flip is now a question of choosing
stadium geometry rather than of waiting for Phase 4's rattle to lower `a_c`.

---

## 6b. What the whole staged set actually does — measured

All five flags on (`SLOPE_CONTACT_FRAME`, `LOAD_TRANSFER`, `C_ROLL = 0.085`,
`D_RIM_MM = 0.05`, `SURFACE_CONSTRAINT`, plus `K_DRAG_RESID = 7.07e-5`), the
canonical rip launch at 8000 rpm, tip geometry swapped on one body:

| stadium | needle | ball | flat |
|---|---|---|---|
| stock (no band, `R_OUT` 180) | 60 s survived, **0.1 m** | 60 s survived, **0.1 m** | **3.3 s `ring_out`**, 1.6 m |
| wall band, `R_OUT` 210 | 60 s survived, 0.1 m | 60 s survived, 0.1 m | **19.5 s `sleep_out`**, **12.8 m**, riding r=204, vmax 2785 |
| wall band, `R_OUT` 280, bigger dish | 60 s survived, 0.1 m | 60 s survived, 0.1 m | 5.0 s `ring_out`, 3.0 m |

**The win is real and is the first of this initiative:** in a shipping-scale
arena the flat bit's death changes from `ring_out` at 3.3 s to `sleep_out` at
19.5 s with a 12.8 m path — a top that runs around the stadium for its whole
life and dies of spin rather than of geometry. That is what the wall band was
for, and it is inside the owner's own 20-45 s spin-life band.

**Three things this does NOT fix, all worth knowing before the flip:**

1. **Needle and ball still park in the pocket.** 0.1 m of travel in 60 s, with
   `vmax` stuck at the 446 mm/s launch speed — they never accelerate at all.
   Phase 2 changes nothing here because it is not a wall problem: it is the
   pocket-park bistability of
   `2026-08-05-slope-contact-frame-measurements.md` §3 (lean settles near 20°,
   the lean azimuth precesses, the drive direction rotates with it and net
   travel averages to nothing). **This is now the biggest single obstacle to
   flipping the set**, and it lives in the centre of the dish, not at its edge.
2. **A bigger stadium is worse, not better.** `R_OUT` 280 with `R_BOWL` 200 and
   a 0.6 dish slope rings out at 5.0 s where the 210 mm arena holds for 19.5 s
   — the steeper dish accelerates the top harder than the wall absorbs. Zone
   sizing is a real design problem with interior optima, not a "make it
   bigger" knob, which is exactly why §7 declines to guess at it.
3. **The flower is unchanged, and Phase 1's diagnosis is re-confirmed.** Same
   stadium, eccentric rip, 30 s:

   | in-plane force budget | excursion | apoapses |
   |---|---|---|
   | full (`C_ROLL` 0.085, drive on) | 1.000 | parked |
   | traverse resistance off | 1.924 | 2 |
   | drive severed | 1.000 | 0 |
   | **both severed — the dish alone** | **3.313** | **22** |

   The dish draws a genuine rosette; the force budget erases it. Exactly Phase
   1 §4, now measured with the constraint corrected and a real wall present,
   so the conclusion survives Phase 2 intact.

Two-body sanity in the same stadium: both bodies live the full window, 5
collisions and 2 wall strikes — the strike path still fires with `K_WALL = 0`,
as intended.

---

## 7. Deliberately not done

**The stadium is not resized.** Choosing `R_BOWL` / apron width /
`WALL_RIM_SLOPE` / `R_OUT` needs the evidence the roadmap asked for and this
session does not have: **real stadium dimensions** (bowl radius and depth,
apron width and slope, overall diameter). Criterion 4 shows the mechanism
works at the shipping radius scale; picking the actual numbers without
measurements would be inventing a stadium, and the shipped geometry is a
deliberate 2026-07-06 owner design decision.

**The return rail is not built.** The roadmap's third Phase 2 item ("the
return rail as real toothed geometry") is blocked on the same evidence
question it names: *what does the rail actually do mechanically — pure
redirect, or genuine acceleration?* Nothing was built toward it.

**`K_WALL` / `WALL_CLIMB_MM_S` / `WALL_RESTITUTION` are not retired.** With a
real wall band the spring is redundant on the containment path, but the
*strike* is not: a blade hitting the wall is a genuine collision, distinct
from the tip riding the surface, and `score_wall.py` gates its recoil, spin
scrub and transverse torque. A config that opens the wall band should set
`K_WALL = 0`; the gate's benches do exactly that.

**`K_DRAG_RESID` stays at 6.0e-4.** Unchanged from Phase 1's reasoning: it can
only drop to the analytic 7.07e-5 once traverse resistance carries the decay
by default, which needs `C_ROLL > 0` as a default, which is part of the
combined flip.

---

## 8. Evidence that would sharpen what comes next

In the ratio-and-yes/no format that has paid off:

* **Stadium dimensions.** Bowl radius and depth, apron width and slope,
  overall diameter — ratios are fine ("the apron is about a third of the bowl
  radius", "the wall is roughly twice as steep as the dish rim"). This is the
  one thing blocking Phase 2's remaining two items.
* **The rail.** Does a top come off the rail *faster* than it went on, or just
  pointed differently? Yes/no is enough to pick the model.
* **How far up the wall does a top actually ride** — near the lip, or only a
  third of the way? That sets `WALL_PROFILE_EXP` directly.
* Still open from Phase 1: does a flat bit visibly **rattle** while it runs
  (buzz-in-place vs travel), and roughly how much slower is a top on a
  scuffed/grippy stadium than a slick one?

---

## 9. Reproducing

`.venv/bin/python`. `sim/score_stadium_geometry.py --skip-umbrella` runs in
~2:15 and contains every bench above (`INERTIAL` = the dissipation-severed
bench, `WOD` = the wall-of-death stadium, `lagrangian_orbit` = the independent
reference integrator). Turn the mechanism on with `SURFACE_CONSTRAINT = 1` and
a `WALL_RIM_SLOPE` above `WALL_LEDGE_SLOPE`, in `sim/params.py` or via
`clone_params`. `sh sim/run_gates.sh` is the full suite.
