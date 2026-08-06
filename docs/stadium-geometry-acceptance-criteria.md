# Stadium geometry — acceptance criteria

**Gate:** `sim/score_stadium_geometry.py` — 7 criteria + 4 severed-mechanism
self-tests. Exit 0 = all pass, 1 = criteria failure, 2 = scorer corruption.

**Phase:** 2 of the 2026-08-05 roadmap, "Stadium as geometry, not a spring".
**Predecessors:** `docs/alignment-acceptance-criteria.md` (Phase 1) and
`docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md`.

---

## What this gate is for

Two things were handwaved, and the first is why the second could never work.

**1. The surface constraint was only half implemented.** `battle.py` integrates
position in the flat horizontal plane, so everything the stadium does to
in-plane motion has to arrive as an in-plane acceleration. Step 2c supplied
exactly one term — gravity's along-slope component, projected horizontally,
`a_r = -g*z'/(1+z'^2)`. That is the right *force*. But a constraint is not only
a force. The Lagrangian for a particle on the surface of revolution `z = h(r)`
(coords `r`, `phi`; `T = m/2*[(1+h'^2)*rdot^2 + r^2*phidot^2]`, `V = m*g*h`)
gives

```
(1+h'^2)*rddot + h'*h''*rdot^2 - r*phidot^2 + g*h' = 0
  =>  rddot = [v_phi^2/r - g*h' - h'*h''*rdot^2] / (1 + h'^2)
```

so **two** terms were missing, both constraint effects rather than forces:

* the `(1+h'^2)` **effective mass** on radial motion. A body climbing a steep
  wall is mostly moving *vertically*; its horizontal coordinate barely
  advances. Dropping this let the centripetal term push outward at full
  strength against a gravity term that had already been divided by it.
* the **wall-curvature choke**, `-h'*h''*rdot^2`. Radial speed carried into a
  surface that is bending upward is spent turning.

Both vanish identically at `h' = 0`, so flat ground is untouched, and both are
a ~20% correction on the shallow centre dish. On a steep wall they decide
everything.

**2. The arena boundary was not a surface at all.** It was `K_WALL*depth` (a
spring), plus a restitution bounce, plus a `WALL_CLIMB_MM_S` threshold above
which the bounce is skipped so ring-out stays reachable, plus a spin scrub —
four phenomenological terms standing in for "there is a wall here", with
`WALL_LEDGE_SLOPE = 0` making everything past the dish a flat strip ending in
a cliff at `R_OUT`.

### The conclusion this falsifies

Under the old model the circular-orbit balance was `v^2/r = g*sin(b)cos(b)`,
whose maximum over **all** slopes is `g/2`. That produced a load-bearing
conclusion in *both* predecessor handoffs — that no dish geometry can contain
the tip drive's 3.6 m/s rolling ceiling under ~1.9 m of arena, so containment
is a drive-model problem rather than a stadium one
(`2026-08-05-slope-contact-frame-measurements.md` §3,
`2026-08-05-phase-1-normal-force-and-alignment.md` §4).

**That ceiling is an artefact of the dropped constraint factor.** With the
constraint integrated exactly, the balance is the textbook banked turn

```
v_phi^2 / r  =  g * tan(beta)
```

which is unbounded. Criterion 4 measures it directly: the old model's
containment **peaks at 964 mm/s near 45 degrees and then falls** as the wall
steepens, while the exact model climbs monotonically to **4006 mm/s** in a
200 mm arena. A near-vertical wall is a wall of death.

---

## Staging

Everything ships **default-off**, the same convention as
`SLOPE_CONTACT_FRAME` / `C_ROLL` / `D_RIM_MM` / `LOAD_TRANSFER`:

| dial | default | meaning |
|---|---|---|
| `SURFACE_CONSTRAINT` | `0` | 1 = integrate the exact constrained radial dynamics |
| `WALL_RIM_SLOPE` | `0.0` | wall steepness at `R_OUT`; equal to `WALL_LEDGE_SLOPE` collapses the band |
| `WALL_PROFILE_EXP` | `2.0` | ramp shape across the band (inert while the band is collapsed) |
| `SURF_CURV_MAX_PER_SUB` | `0.001` | solver-stability cap, only active with the constraint on |
| `N_SUB_SURF_MAX` | `4000` | cap on the surface gate's substeps |

Criterion 6 gates the no-op as **bit-identity** against an inline
re-implementation of the pre-Phase-2 surface and dynamics, not as
approximate agreement.

---

## The three-zone surface

`dish_slope` / `dish_height` / `dish_curvature` now describe one surface in
three zones:

```
centre dish    r <= R_BOWL_MM   z' = BOWL_WALL_SLOPE * (r/R_BOWL)^BOWL_PROFILE_EXP
outer apron    r <= R_WALL_MM   z' = WALL_LEDGE_SLOPE
boundary wall  r >  R_WALL_MM   z' = LEDGE + (RIM-LEDGE) * u^WALL_PROFILE_EXP
                                u = (r - R_WALL) / (R_OUT - R_WALL)
```

`godot/scripts/Arena.gd::bowl_height` is a term-for-term port, so the rendered
dish is the surface physics runs on. (Before this it clamped `r` to `R_BOWL`
and drew a flat strip outside regardless of `WALL_LEDGE_SLOPE` — the drawn and
simulated surfaces silently diverged for any sloped-apron config.)

---

## Criteria

### 1. The engine's radial motion IS the constrained motion

`battle.py` integrates in Cartesian x/y with an in-plane radial acceleration;
`lagrangian_orbit` in the gate integrates the polar EOM straight off the
Lagrangian with RK4 at `dt = 2e-5`. Neither is derived from the other — they
share only `dish_slope`/`dish_curvature`, the surface itself, which is the one
thing both are entitled to agree on.

Run from the same **eccentric** initial condition (`rdot0 != 0` on purpose — a
circular one would multiply the wall-curvature term by zero and pass without
ever exercising it) on the inertial bench, the radius traces must agree.

**Bound:** worst relative error <= 2% over >= 100 samples.
**Measured:** 4.2e-3 over 151 samples.

### 2. Banked-turn balance

A circular orbit launched at `v^2 = g*r*tan(beta)` holds its radius, and the
**old** model's own balance speed `sqrt(g*sin*cos*r)` does not. Both halves
matter: the first says the exact model's equilibrium is the textbook one, the
second says the difference is not a rounding detail.

**Bound:** banked drift <= 1.5 mm; old-balance drift >= 5 mm, at each of
`WALL_RIM_SLOPE` 2 / 5 / 10.
**Measured:** 0.2 / 0.4 / 1.0 mm banked, against 34.5 / 71.2 / 105.6 mm.

### 3. `N = m*g/cos(beta)` — the cross-check against Phase 1

Phase 1's `surface_load_factor` came from Newton projected on the surface
normal (`score_alignment.py` criteria 1-3). The banked balance comes from the
Lagrangian. Substituting one into the other predicts

```
load = 1 + z'*(g*z')/g = 1 + z'^2
  =>  N = m*g*n_z*load = m*g*sqrt(1+z'^2) = m*g/cos(beta)
```

the textbook banked-turn normal force. Neither formula was fitted to the
other, in different sessions, from different equations — so agreement to
machine precision is real evidence rather than a tautology.

**Bound:** relative error <= 1e-9 at `z'` = 0.3 / 0.5 / 1 / 2 / 5.
**Measured:** worst 1.4e-16.

### 4. The `g/2` containment ceiling is an artefact, and a steep wall holds the drive

One speed sweep at `r = 175 mm` (binary search for the fastest circular launch
that stays in), across `WALL_RIM_SLOPE` 0.4 / 2 / 5 / 10, gates three things:

a. under the exact constraint the ceiling grows **monotonically** with wall
   steepness (`v_max^2 = g*r*tan(beta)`, unbounded);
b. under the old model it is **non-monotone** — it peaks and falls away,
   because `sin(b)cos(b) <= 1/2`;
c. the headline: a near-vertical wall in a **200 mm** arena holds the tip
   drive's own rolling ceiling, `a_c*omega = 3639 mm/s` at 8000 rpm for
   PagodaCalm's measured 4.343 mm facet.

**Bound:** exact monotone; old peaks then falls; ratio at the steepest wall
>= 3x; exact ceiling >= 3639 mm/s.
**Measured:** exact `[907, 1829, 2843, 4006]`, old `[849, 964, 745, 561]`
(peak 964), ratio 7.14x.

### 5. Ring-out is overshoot, not a threshold

With `K_WALL = 0` there is no spring anywhere, and `WALL_CLIMB_MM_S` only ever
gates a strike's restitution — so the only thing that can contain a body on
this bench is the shape of the ground. Two halves:

a. **Energy honesty.** The constrained mechanical energy
   `1/2*[(1+h'^2)*rdot^2 + v_phi^2] + g*h` is conserved along an eccentric
   bench orbit. The wall-curvature term is exactly what makes this true.
b. **The escape threshold IS the energy budget.** A purely radial launch (zero
   angular momentum, so it climbs straight up the wall) escapes iff its kinetic
   energy clears the climb to `R_OUT`:
   `v_esc = sqrt(2*g*dh / (1 + h'(r0)^2))`. Binary-searched against that
   closed form.

**Bound:** energy drift <= 3%; escape threshold within 10% of the closed form.
**Measured:** drift 2.5%, threshold 2016 vs 2007 mm/s predicted (0.4%).

The 3% bound is a measured floor, not a target — see the substep note below.

### 6. The default is a strict no-op

Not "close" — the same arithmetic. `dish_slope` / `dish_height` /
`dish_curvature` / `surface_radial_accel` must equal an inline
re-implementation of their pre-Phase-2 versions **exactly** (`abs diff ==
0.0`), at 4000 radii spanning all three zones out to `1.5 * R_OUT`, for three
configs: shipped defaults, a sloped apron, and the box stadium.

This is what lets the 18 pre-existing gates stand as the regression evidence
for this landing.

**Measured:** 0.0 for all four functions across all three configs.

### 7. No regression

`score_stadium.py`, `score_wall.py`, `score_box_stadium.py` run in full.
Criterion 6 is the argument that this cannot fail; criterion 7 is the check
that the argument is true.

---

## Self-tests (run first; exit 2 if any severed mechanism goes undetected)

| # | severed | must fail |
|---|---|---|
| S1 | the radial effective mass — `(1+z'^2)` division and the `z'^2*v_phi^2/r` term, keeping gravity and the choke | criterion 2 |
| S2 | the wall-curvature choke `-z'*z''*rdot^2` (the term that makes the constrained energy an integral of the motion) | criterion 5 |
| S3 | the wall band itself — every config forced back to the flat constant-slope strip | criterion 4 |
| S4 | anti-gaming on the no-op check: a deliberately non-collapsing wall band default | criterion 6 |

---

## The surface substep gate

The exact constraint terms are **velocity-dependent**, so unlike the old
position-only gravity pull (which semi-implicit Euler integrates
symplectically — measured energy drift 4e-4 over 4 s) they carry genuine
first-order energy error, and it scales with how fast the surface bends
underneath the body.

Measured on the gate's 83-degree wall band, 4 s bench:

| substep control | energy drift |
|---|---|
| spin gate alone (`dt_sub` = 2.08e-4 s) | -14.2% |
| `SURF_CURV_MAX_PER_SUB = 0.003` | -5.8% |
| `SURF_CURV_MAX_PER_SUB = 0.001` | **-2.1%** |
| `SURF_CURV_MAX_PER_SUB = 0.0005` | -2.7% (no further gain) |

`battle.frame_n_sub` gained a third gate alongside the spin and contact ones,
bounding the change in surface slope a body crosses per substep,
`|z''*rdot| * dt_sub`. It is active **only** with `SURFACE_CONSTRAINT` on —
with it off there is no `z''` term in the dynamics at all, so the gate would be
refining against a stiffness that is not there, and defaults stay bit-identical.

The error is always a **loss**: the integrator dissipates, it never
manufactures energy. Cost is 2.3x substeps on the wall band and **nothing** on
the shipping stadium, where the spin gate is already binding (measured 1.4 s
for a 20 s solo either way).

---

## Reproducing

`.venv/bin/python`. `sim/score_stadium_geometry.py --skip-umbrella` runs in
~2:15 and contains every bench above:

* `INERTIAL` — the dissipation-severed bench (friction, drag, traverse
  resistance, impulse damping, vertical kicks and the wall spring all zero) so
  the only thing acting in-plane is the constraint.
* `WOD` — the wall-of-death stadium, sized near the shipping arena
  (`R_OUT` 180 -> 200) so criterion 4's headline is a statement about an arena
  the game could actually use.
* `lagrangian_orbit` — the independent polar RK4 reference.

`sh sim/run_gates.sh` is the full suite.
