# Collider — Physics Engine Design Brief

**Product:** Arc, a 3D battling-tops game.
**This document scopes:** Collider, the standalone physics engine that drives it.

Collider is the physics core for Arc. It has no rendering, no game engine, no UI — it is
a headless simulation library. Given a top's physical properties and a set of simulation
parameters, it produces a trajectory: a time series of position, spin, and orientation. A
separate renderer (the reference implementation uses Godot 4) reads that trajectory and
draws it. Collider never touches a frame buffer and the renderer never touches physics
state — the boundary between them is a plain data file.

This brief covers: the hard architectural constraints, the physical model that's already
built and validated (a single top spinning down in a bowl), the data schemas involved, the
open design work ahead (multi-top collision, sequential-launch matches, a derived-stats
display), and a condensed set of research findings and prior-art notes that should inform
that open work.

---

## 1. Architectural constraints (non-negotiable)

- **Physics owns all motion. The renderer owns none.** No game-engine rigid-body solver,
  no physics computed inside the render loop. The renderer's only job is: read a
  trajectory, animate it, and show a HUD.
- **Headless and deterministic.** The engine must run start-to-finish from a script, with
  no renderer attached, and produce the same output for the same input every time. This
  isn't a style preference — the engine's own acceptance tests are headless pass/fail
  checks on the output trajectory (see §3), and later features (replays, server-side match
  verification, automated tuning) all depend on this holding.
- **Fixed timestep, independent of display framerate.** The simulation steps on its own
  clock; the renderer interpolates between emitted steps for smooth playback at whatever
  framerate the display runs.
- **The trajectory file is the entire contract.** Anything the renderer needs to draw must
  be in that file. The renderer must never need to reach back into physics internals.

---

## 2. Input model: what defines a "top"

A top is a physical object assembled from one or more solid parts (in the reference
implementation, STL mesh files sharing one coordinate origin — no per-part alignment
step). Each part's material is inferred from convention (e.g. a part named with
`metal`/`steel`/`iron` etc. is treated as steel; anything else as a lighter plastic), and
material determines density for mass/inertia purposes.

From the assembled geometry, a precompute step derives a standardized properties record
(the **props** schema) — this is the only interface the physics engine needs; it never
touches raw geometry itself:

```json
{
  "name": "example-top",
  "total_mass_g": 44.6,
  "I_spin": 15680.0,
  "com_height_ratio": 0.242,
  "r_env": [28.1, 28.3, "... 360 samples, contact radius by angle around the spin axis ..."],
  "bit_tip": "flat",
  "n_parts": 4
}
```

- `total_mass_g` — total mass in grams.
- `I_spin` — moment of inertia about the spin axis (g·mm²).
- `com_height_ratio` — center-of-mass height as a fraction of total height (higher =
  "tippier").
- `r_env` — the contact radius as a function of angle around the spin axis, sampled at
  360 points. This is what makes a top's silhouette (round vs. lobed/spiky) a physical
  input rather than a cosmetic one — it's the basis for the collision contour in §6.
- `bit_tip` — contact-point shape at the bottom (e.g. flat vs. pointed); affects
  friction/precession behavior.

The mesh-analysis step that turns raw STL geometry into this props record (mass
integration, moment-of-inertia calculation, `r_env` sampling, material-density lookup,
bit-tip classification) **is included in this repository**: `sim/analyze.py`. `sim/
precompute.py` wraps it to produce `props.json` for the simulator — see CLAUDE.md's
"Tier-0 reference numbers" section for how to run it against a combo folder.

**Reference calibration data.** Two reference tops, chosen to be physically opposite, were
used to validate the model below. Treat these as ground-truth calibration targets, not
authored balance numbers — they came from measuring real physical designs:

| | Reference A (light/defender) | Reference B (heavy/attacker) |
|---|---|---|
| total mass | 44.6 g | 101.5 g |
| I_spin | 1.568e+04 g·mm² | 4.720e+04 g·mm² |
| roundness | 0.060 (round) | 0.113 (lobed) |
| contact lobes | 8 | 18 |
| COM height ratio | 0.242 | 0.285 |
| bit tip | flat | flat |

**Fixture gap — CLOSED 2026-07-03:** Reference B's full geometry-derived props (including
the 360-sample `r_env` contour) are now checked in at `props_ref_b.json`, derived by
running `precompute.py` against `Community Designs/Leftburst/THE FIST/` (gitignored dev
corpus; the fixture is derived numbers, not the raw STL — see CLAUDE.md's "zero bundled
top designs" invariant). One discrepancy vs. the Tier-0 table, diagnosed while closing
this: the folder today holds only 3 STLs (blade top/metal/bottom) and **no bit part** —
the table's 4-parts / 101.5 g / flat-bit numbers were derived when a ~1.9 g bit STL was
still present. The surviving 3-part fixture (99.6 g, I_spin 4.716e4, com_hr 0.279) is
within ~2% of the table on every simulation-relevant prop, so it stands as Reference B;
`bit_tip` is `unknown` until a bit is re-added (bit interchangeability is planned work).

**Known open item (2026-07-02) — RESOLVED 2026-07-03:** the old `sim/params.py` values
only passed Unit 1's gate against Reference A; Reference B failed criterion 1
(`std_r=1.1mm`, needs >3.0) because the orbit-radius drive term scales as `1/i_spin_factor`
and THE FIST's `i_spin_factor≈3` left the orbit too stiff to drift. Fixed by re-tuning the
phenomenological constants (`K_PREC` 1.0→8.0, `K_ORBIT_DAMP` 0.005→0.04) — thresholds
untouched, per the mandate above. The config was chosen from the set of
both-references-pass configs by a robustness sweep: criterion 1 must also hold across
synthetic I_spin factors 0.5x–5x of Reference A (the corpus variety range); the chosen
config passes 8/8 sweep points. Both references now score 5/5.

**Second independent calibration source: `Calibration Data/SwitchPro/`** (gitignored dev
corpus, see CLAUDE.md). Real measured friction/inertia/collision data contributed by
community collaborator SwitchPro — a different kind of ground truth than the STL-derived
references above: measured friction torque and RPM-decay curves for real combos, a worked
linear-momentum elastic-collision example directly comparable to Unit 2 criterion 1, and
~1000 rows of combo-vs-combo comparisons across real parts. See its `README.md` for what
each sheet covers. Where this repo's `k_drag * spin^2` drag model is phenomenological
(fit to hit Unit 1's gate, not derived from friction physics), SwitchPro's data models
drag from actual friction torque — worth cross-checking the two, and potentially informing
a more physically-grounded drag law, though the current model isn't broken and doesn't
need replacing just because a richer alternative exists.

---

## 3. The physical model (built and validated)

This is the "one top in a bowl" model — the foundational unit, since if a single top
doesn't feel alive, nothing built on top of it will. It is deliberately **not** a full
gyroscopic tensor integration; it's a simplified precession model tuned to look and feel
correct, validated against automated criteria (§4) rather than against a rigorous physics
derivation. This is a legitimate, precedented design choice — see §7.

**State:** `(orbit_r, orbit_angle, spin, wobble_phase)` — polar orbit position, spin rate
(rad/s), and a phase used to drive wobble oscillation. (An earlier draft used raw
`x, y, vx, vy`; the polar form proved more controllable and is what's actually
implemented.)

**Per-step update** (fixed timestep `DT`):

```
1. Spin decay (quadratic drag):
     dspin = -K_DRAG * spin^2 * DT
     spin  = max(spin + dspin, 0)

2. Wobble amplitude grows as spin falls (gyroscopic instability near death):
     wobble_amp = LEAN_0 + K_WOBBLE * max(0, 1 - spin/spin_0)^2
     lean_angle = wobble_amp * abs(sin(2*pi*WOBBLE_FREQ_HZ * t + wobble_phase))

3. Orbit angular velocity — physical precession, inversely proportional to spin and
   moment of inertia (higher I_spin or higher spin -> slower precession -> tighter orbit):
     orbit_omega = K_PREC_ANG * lean_angle / (I_spin_factor * max(spin, 1))
     orbit_angle += orbit_omega * DT

4. Orbit radius — lean drives the orbit outward, floor friction damps it back in:
     dr = (K_PREC * lean_angle / I_spin_factor - K_ORBIT_DAMP * orbit_r) * DT
     orbit_r = clamp(orbit_r + dr, 0, R_BOWL)

5. Topple: primary trigger is wobble amplitude exceeding a critical angle; a spin-floor
   check is kept as a backup trigger. Either one ends the run.
```

`I_spin_factor` is the top's `I_spin` normalized against a reference value, so a top with
3x the reference moment of inertia precesses proportionally slower and settles into a
tighter orbit — this is what makes heavier/higher-inertia tops visibly behave differently
from lighter ones without hand-authoring the difference.

**K_DRAG is derived, not searched.** The quadratic-drag ODE has a closed-form solution:
given a target half-life `t_half` (time for spin to fall to half its starting value),

```
K_DRAG = 1 / (spin_0 * t_half)
```

This is important enough to call out on its own: an earlier attempt to find `K_DRAG` by
trial-and-error search landed on a value that was wrong by roughly 3.5x (target half-life
was ~45s at 3000 RPM start; the searched value produced ~160s). Deriving it analytically
from the desired half-life avoids that failure mode entirely and should be treated as a
one-time calibration step, not a tunable. The remaining constants (`K_PREC`, `K_PREC_ANG`,
`K_WOBBLE`, `K_ORBIT_DAMP`, topple thresholds) don't have a comparable closed form in this
simplified model and are tuned phenomenologically against the acceptance criteria below.

Example calibrated values from the reference implementation (starting spin 3000 RPM,
45s target half-life, 80mm bowl radius) — useful as a sanity-check starting point, not as
required constants:

```
K_DRAG            = 7.07e-5      (derived, see formula above)
K_PREC            = 1.0          (explore: 0.5 – 5.0)
K_PREC_ANG        = 48.0         (explore: 20 – 80)
K_ORBIT_DAMP      = 0.005 s^-1   (explore: 0.003 – 0.02)
K_WOBBLE          = 0.9 rad      (explore: 0.5 – 1.5)
LEAN_TOPPLE_RAD   = 0.65 rad     (primary topple trigger)
SPIN_TOPPLE_RPM   = 100          (backup topple trigger)
R_BOWL_MM         = 80
DT                = 0.02 s
```

---

## 4. Acceptance criteria ("does it feel real")

This is the actual quality bar the model above was built and tuned against — a headless,
automated scorer, not a subjective playtest. It reads a trajectory and checks five
independent criteria. All five must pass:

1. **Orbits/drifts** — the top actually moves. `mean(r) > 8mm` and `std(r) > 3mm` over its
   alive lifetime (rules out "sits motionless at center").
2. **Spin decays realistically** — half-life between 10s and 90s. Too fast reads as
   instant death; too slow reads as spinning forever.
3. **Topples convincingly** — the top must actually die before the simulation's time
   limit, and its mean lean angle in the final 2 seconds before death must exceed ~20°
   (0.35 rad). It must visibly destabilize before falling, not snap off cleanly.
4. **Higher moment of inertia -> tighter orbit** — re-run the same top with 3x its
   `I_spin` (drag scaled down slightly, since heavier tops have proportionally less
   relative drag); the high-inertia run's mean orbit radius must be at least 10% smaller
   than the baseline.
5. **Higher center-of-mass height -> topples sooner** — re-run the same top with 1.5x its
   `com_height_ratio`; it must topple at least 12% earlier than the baseline.

**Anti-gaming self-check.** Before scoring anything real, the scorer constructs a fake
degenerate trajectory by hand — a top sitting motionless at the origin (`x=y=0`), spin
that never decays, and a fixed tiny lean — and asserts it *fails* criteria 1, 2, and 3.
If it doesn't, the scorer itself is broken (aborts loudly rather than silently passing bad
implementations). This guards against a physics model — or an automated tuning process —
finding a trivial, non-physical way to satisfy the numeric thresholds.

---

## 5. Trajectory output schema

**Current schema** (validated against the model above):

```json
{
  "props": { "name": "...", "I_spin": 15680.64, "com_height_ratio": 0.2417, "total_mass_g": 44.6 },
  "params": { "...": "the constants used to produce this run" },
  "dt": 0.02,
  "spin_0": 314.159,
  "alive_duration_s": 87.3,
  "steps": [
    { "t": 0.0, "x": 20.0, "y": 0.0, "spin": 314.16, "lean": 0.050, "alive": true },
    { "t": 0.1, "...": "..." }
  ]
}
```

**Schema evolution needed before multi-top work starts.** The single-top schema above is
correct for what it does today but under-specified for where this is headed (§6–7). Bake
these in early — they're schema shape, not physics, and cost nothing now but a rewrite
later if skipped:

- **A per-body id on every step.** The current format implicitly assumes one body per
  file. Multiple tops sharing an arena need every step tagged with which body it belongs
  to, and a shared clock/frame index across all bodies in a match.
- **Lean direction, not just lean magnitude.** `lean` today is a scalar — the renderer
  has no way to know *which way* a top is tilting, and has to fake the topple direction
  from the orbit's tangent. That fake will look visibly wrong exactly when it matters most
  (a top toppling convincingly is one of the five acceptance criteria). Emit lean azimuth
  alongside lean magnitude at minimum; a full orientation quaternion is the more robust
  long-term choice, since a reduced two-parameter tilt encoding degrades once a top tips
  far enough to fall fully onto its side (see §7 on gimbal lock).
- **Treat every output as a "segment," not "the whole life of a top from t=0 at rest."**
  A segment has an explicit start time and a seed state (position, spin, lean, orbit —
  whatever the body's state is at that instant), rather than hardcoding "everything starts
  at rest at the beginning." This one change is what makes the sequential-launch match
  structure in §7 an additive feature instead of a rewrite.

---

## 6. Open design work: two-body collision

Not yet built. This is the next unit of work once the schema above is in place.

- **Contact model.** Use the `r_env` contour (§2) for the actual collision shape — this is
  what makes lobed/spiky tops behave differently from smooth round ones on contact. A
  simple circle-vs-circle model throws that input away entirely; treat contour-based
  contact as a hard requirement, not an optimization.
- **Knockback (linear impulse).** A standard 1-D restitution impulse along the
  center-to-center contact axis, plus a small position correction proportional to
  penetration depth to prevent overlap, is a reasonable and well-precedented starting
  point (see the public reference implementation in §8 for a concrete, working version of
  this — with one documented bug worth avoiding: **add** the impulse to each body's
  existing velocity, don't overwrite velocity with it, or you erase whatever motion the
  body had going into the collision).
- **Spin transfer ("spin-steal") — open, unsolved problem.** This is the mechanic most in
  need of original design work; no known public reference implementation solves it (see
  §8). The working hypothesis to prototype: a "gear-meshing" model, where two
  opposite-spinning tops' contact points behave like meshing gears, transferring angular
  momentum from the faster spinner to the slower one. This is a design hypothesis sourced
  from hobbyist community discussion, not a derived physical law — treat it as something
  to build and evaluate against feels-real-style acceptance criteria (analogous to §4),
  not as settled physics.
- **Numerical caution.** Any friction term based on relative slip velocity must be
  regularized near zero velocity — naive Coulomb friction (`F = -μN · v/|v|`) is undefined
  exactly at `v=0`, and two colliding tops' contact-point relative velocity crosses zero
  routinely (e.g. head-on hits). Use a regularized form such as
  `F = -μN · v / sqrt(v_x^2 + v_y^2 + Λ^2)` for a small constant `Λ`.
- **Point vs. patch contact.** A true point-contact tip produces *zero* friction torque
  about the vertical axis by construction — only a finite-radius contact patch produces
  meaningful torsional friction. If tips are modeled as points, know that `K_DRAG` is
  implicitly standing in for a physically-absent term. That's a fine simplification, just
  worth being aware of if drag behavior needs revisiting later.

---

## 7. Open design work: sequential-launch matches

Arc's match structure has no continuous player input during a battle — control is
launch-time only (this is a deliberate design constraint: pure physics after launch, no
mid-flight steering). But tops are **not** all launched simultaneously — players take
turns launching tops one at a time into a shared arena over the course of a match, so a
top already spinning can get hit by one that didn't exist yet when the first was launched.

This is a specific, well-understood shape — **piecewise-deterministic simulation with
discrete injection events** — and it's simpler than it first sounds, because a later
launch can never retroactively change an earlier top's already-computed past. That means
this never needs rollback (unlike, say, fighting-game netcode): you only ever simulate
forward from "now," never backward.

**The model:**

- The match is a sequence of **segments**. Segment 1 simulates just the first top from
  its launch. When the second top launches, snapshot the live state of everything already
  in the arena at that instant, add the new top's launch parameters, and simulate a new
  segment forward from there with all bodies now present. Repeat for each subsequent
  launch (and for any other discrete event — an environmental/arena change is handled
  identically: snapshot, inject, resume).
- A match is fully reproducible from: the initial top designs, plus an ordered,
  timestamped log of launch (and other injection) events, plus a seed for any randomness
  used. That log is tiny (kilobytes) — replays and server-side match verification both
  reduce to "re-run the segments from the log."
- **Cross-platform floating-point determinism is the one real hazard** if independently
  computed replays need to match bit-for-bit across different machines/architectures —
  this is a known-hard problem in general. The simplest way to sidestep it: one
  authoritative simulator computes each segment and hands the resulting trajectory to
  every renderer; renderers never compute their own physics or need to agree on floating
  point behavior with each other.
- **Win conditions are not yet specified** beyond "a match resolves to a result." Whatever
  the actual rule ends up being (last top still spinning, knocked out of the arena,
  time-based, etc.), it should be derivable purely from the physics engine's existing
  per-top `alive`/position output — it shouldn't require new physics.

This segmented structure is why the schema note in §5 (treat every trajectory as a seeded
segment, not "starts at rest at t=0") matters even for a single-top build: getting that
shape right now makes multi-top sequential launches an additive feature later rather than
a format rewrite.

---

## 8. Open design work: derived-stats display

Not yet built. Design principle to carry forward: any stat shown to a player (attack,
defense, stamina, or similar) must be **computed from the physical props** (§2) — mass,
I_spin, COM height, contour roundness, etc. — never hand-authored or manually balanced. A
top's competitive character is meant to be an emergent consequence of its physical shape,
not a stat sheet layered on top of it after the fact.

---

## 9. Research findings and prior art

Condensed from a literature and prior-implementation survey conducted specifically to
de-risk this model before committing to it further.

**What's already validated by outside precedent:**

- Writing physics from scratch instead of using an engine's rigid-body solver
  (Bullet/PhysX/Jolt/etc.) is a legitimate, precedented approach for this genre — engine
  solvers generally don't simulate gyroscopic precession out of the box anyway.
  [BattleBeyz](https://github.com/TheRickyZhang/BattleBeyz) is a real, public,
  from-scratch C++ battling-top-style physics game with zero external physics libraries
  (verified against its build config) — independent confirmation this bet is sound.
- Separating physics into a headless step that produces an intermediate data structure,
  which a renderer consumes without ever touching physics state, mirrors MuJoCo's own
  internal architecture (physics step → scene population → render, as three explicitly
  separate stages). This engine's file-based trajectory handoff is a stricter variant of
  the same pattern, not a novel or risky one.
- Semi-implicit (symplectic) Euler integration — update velocity before position, apply
  accumulated forces once per step — is the right choice over higher-order methods like
  RK4 for this kind of oscillatory, low-degree-of-freedom system. RK4 tends to leak energy
  over long integrations; semi-implicit Euler is simpler and holds up better here, and
  it's independently what BattleBeyz's C++ implementation also uses.
- A reduced two-parameter tilt encoding (lean magnitude + azimuth) is more robust than
  full three-axis Euler angles for this system, but it degrades once a top tips far enough
  to fall fully onto its side (a full orientation representation, i.e. a quaternion, is
  needed to represent that state without the classic Euler-angle gimbal-lock failure mode
  — this is the same reasoning behind the schema note in §5).

**What a public reference implementation gets wrong or leaves undone** (i.e., don't expect
to find this solved elsewhere — see BattleBeyz specifically):

- Its physics runs inline in the render loop, using wall-clock frame delta as the
  timestep, with unseeded randomness — no headless mode, no fixed timestep, no replay
  capability. It's a live demonstration of exactly the failure mode this engine's
  architecture is designed to avoid (non-reproducible, framerate-dependent physics).
  Nothing about its architecture is worth copying.
- Its collision shape is a plain circle-vs-circle — no per-angle contour. The `r_env`
  contour model in §2/§6 is already more expressive than this reference implementation's
  collision geometry.
- Its "spin-steal" mechanic for opposite-spinning tops is an explicit unimplemented stub;
  same-spin collisions use a random-sample "recoil" fudge rather than any real angular
  momentum transfer. There is no working spin-transfer model to borrow from this or any
  other source found — treat it as this project's own open design problem (§6).
- Its one genuinely useful, liftable piece is the linear knockback impulse formula
  (standard restitution + de-penetration along the contact axis) — with the specific bug
  noted in §6 to avoid when adapting it.

**Numerical/modeling notes to carry into collision work (§6):**

- Regularize any friction term that divides by relative slip velocity — it's undefined
  exactly at zero, and collisions cross zero relative velocity routinely.
- A point-contact tip produces no torsional friction torque by construction; only a
  finite-radius contact patch does. If tips are modeled as points, a drag coefficient is
  implicitly standing in for that absent term.
