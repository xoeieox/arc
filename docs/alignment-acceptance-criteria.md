# Alignment / normal-force acceptance criteria (Phase 1)

**Gate:** `sim/score_alignment.py` — 7 criteria + 3 severed-mechanism self-tests.
**Landed:** 2026-08-05.
**Scope:** the contact NORMAL FORCE (rooted), the launch ATTITUDE degree of
freedom (new), and the rosette/"flower" (measured, and re-diagnosed).

---

## What this phase was asked to root

Two linked abstractions in `battle.py`:

1. **`contact_tilt_factor`** computed grip as
   `cos(|lean − K_SURF_TILT·atan(slope)|)`. That asserts the spin axis tracks
   0.95× the local surface tilt — but nothing in the rigid-body dynamics ever
   made it true. `K_SURF_TILT` appeared in exactly one place, only as a grip
   scalar.
2. **The normal force was quasi-static**, `N = m·g·cos(slope)` — the force
   needed to hold a body at REST on the slope. No load transfer from the COM's
   own acceleration, even though a top banked into a fast orbit visibly presses
   harder into the dish.

Item 2 is now rooted. **Item 1 is falsified** — see criterion 4. That is the
headline result of this phase, and it redirects the roadmap.

---

## The rooted normal force

`battle.surface_load_factor(b, params, vcx, vcy)` returns `N / (m·g·cos(slope))`.

A grounded body's COM is slaved to the stadium surface (`z_com = dish_height(r)
+ h`), so it has a real vertical acceleration whenever it crosses curved ground.
Newton on the COM, projected onto the surface normal (which kills the
tangent-plane friction force):

```
N = m · (a · n̂ + g · n_z)
```

The constraint supplies the vertical part, `z_com" = z"(r)·ṙ² + z'(r)·r̈`, and in
polar coordinates `r̈ = a_r + v_φ²/r`. Substituting, with
`n̂ = (−z' ê_r + ê_z)/√(1+z'²)`, **the in-plane acceleration `a_r` cancels
exactly**:

```
a · n̂ = (z"·ṙ² + z'·v_φ²/r) / √(1+z'²)
load  = 1 + (z"·ṙ² + z'·v_φ²/r) / g
```

That cancellation is what makes this well-posed rather than circular: `N` feeds
the friction force, and if `N` depended on the friction force every substep
would need an implicit solve. It does not — `N` depends only on position and
velocity.

`dish_curvature(r, params)` is the new `z"(r)`, differentiating `dish_slope`
term for term (0 on the outer apron and for the box stadium, same as
`dish_slope`).

`LOAD_TRANSFER = 1` switches it on. When it is on, `grip` is identically 1 and
`K_SURF_TILT` leaves the dynamics entirely: there is exactly ONE normal force,
feeding both the traction and the ground reaction whose torque precesses the
body. With `LOAD_TRANSFER = 0` the engine is byte-identical to the pre-Phase-1
model (criterion 7a).

Measured: load factor reaches **2.84** on a fast orbit in an enlarged bowl, and
stays under **1.21** everywhere in the shipping stadium at realistic speeds.

---

## The launch attitude DOF

Before this, `Body` seeded `q = identity` unconditionally — **every top launched
perfectly upright**, and the launch contract (`x, y, vx, vy, spin_rpm, spin_dir,
rot, t`) had no attitude field at all. A real rip almost never lands a top on
its axis, and the owner's playtest note is that "any small launch tilt makes it
drive hard like a wheel", so this was the single most behaviour-defining launch
degree of freedom missing from the model.

`lean_deg` — angle between the spin axis and the WORLD vertical at launch (not
the local surface normal: the launcher is held in the room, not normal to the
dish). `lean_az_deg` — the world azimuth the axis tips toward, `0 = +x`,
`90 = +y`, the same convention as every other angle in the codebase. Both
optional, both default `0.0`, which leaves `q` exactly at identity so every
existing launch log, gate fixture and replay is untouched.

The launch dict is passed through verbatim by `match.py` and `arc_pipeline.py`,
so no pipeline conversion was needed (unlike `aim_deg`/`power_mm_s`). Godot's
setup panel exposes the magnitude as a "Launch tilt (deg)" slider and ties the
azimuth to the aim direction — the top tips the way it is thrown; the two are
independently addressable by writing the launch entry directly. The setup ghost
stands at its launch attitude, so a tilted rip is visible before it is fired.

---

## Criteria

### 1. The load factor IS the surface constraint

Takes a real trajectory, differentiates the COM path **numerically** twice (the
vertical channel from `dish_height` of the sampled radius), builds `N` straight
from Newton, and compares against `surface_load_factor`. It never uses the
derivation above, so agreement validates both the algebra — notably the `a_r`
cancellation — and the code. Tolerance 5% is a loose bound on the truncation
error of second-differencing a `DT = 0.02` emitted path; the failures this
guards against (a wrong term, a missed cancellation) are order-1.

Measured: worst relative error **0.004** over 596 grounded samples.

### 2. Load transfer is real, correctly signed, and bounded

- Flat ground — box stadium, the bowl's exact centre, a zero-slope config —
  returns **exactly 1.0**, a strict no-op.
- On a slope the extra load is **exactly quadratic** in orbital speed (the
  `v²/r` centripetal term; measured ratio 4.000 for a doubled speed) and rises
  with slope at fixed speed.
- Clamped at 0. A bowl can only ever ADD load (`z'` and `z"` are both positive
  everywhere on one), so the clamp is probed on a **dome** — a negative
  `BOWL_WALL_SLOPE`. Crossing one fast enough drives the required `N` negative,
  which physically means the body has left the ground; the clamp is the
  conservative floor until unloading into a genuine ballistic launch is
  modelled.

### 3. `N`'s dynamical role — axis lean is proportional to it

Load transfer must not merely exist as a number; it must move the dynamics by
exactly as much as it claims to. On the **cone bench** (`BOWL_PROFILE_EXP = 0`,
so the surface tilt β is constant and exactly known; friction and every
dissipative channel severed, so the orbit stays exactly circular and the only
surviving contact term is the ground reaction) the axis settles at a small lean
set by the balance between the pivot torque (∝ N) and the gyroscopic stiffness
of the forced precession (independent of N). So

```
lean(LOAD_TRANSFER=1) / lean(LOAD_TRANSFER=0)  ==  the load factor
```

One measured number checks the load-factor formula and its physical role at
once, and it is a check no amount of retuning a grip scalar could pass.

Measured, load factor 1.2000: lean ratios **1.253 / 1.242 / 1.238** at
4000/8000/16000 rpm (worst error 4.4%, tolerance 10%).

### 4. Gyroscopic stiffness — the law that REPLACES `K_SURF_TILT`

**This is the criterion that falsifies the phase's own premise, and it is
gated deliberately.**

The real steady-orbit balance is between the pivot torque (`~ h·N`, fixed) and
the rate of change of angular momentum the forced precession demands
(`~ I₃·ω·Ω_orbit`), so the alignment ratio goes as

```
θ / β  ~  h·N / (I₃ · ω · Ω_orbit)
```

Two consequences, both measured on the cone bench:

- **Scaling** — doubling spin HALVES the lean. Alignment is not a geometric
  property of the surface at all; it is a property of how fast the top is
  spinning. Measured over a 4× spin range: **2.15, 2.06** (gate 1.8–2.4).
- **Magnitude** — at 8000 rpm the ratio is **0.0194**. `K_SURF_TILT = 0.95`
  overstates it by a factor of **49**. Load transfer moves it from 0.0156 to
  0.0194, i.e. by 25%, where ~6000% would be needed.

**A top at battle rpm on a bank genuinely stays world-vertical.** That is
correct physics, and it is why `contact_tilt_factor` is retired rather than
retuned. The ratio does rise as spin decays — which is exactly the late-life
lean growth the sim already shows — but it is small for the whole of a top's
useful life.

### 5. The launch attitude DOF

- **Seeds exactly** — the first trajectory sample reports the requested
  magnitude and azimuth (tolerance set by the trajectory schema's own emission
  rounding, not by the seeding).
- **Zero is a no-op** — omitting it, and passing `0.0`, produce byte-identical
  trajectories.
- **Behaviourally live** — a tilted launch measurably changes where the top goes
  (measured 286 mm of path deviation over 4 s). A launch DOF the dynamics
  ignores is not a DOF.
- **Gyroscopically conserved** — on the frictionless cone the tilt neither
  decays to nothing nor runs away (8.0° held at 7.8–9.0°). This is the check
  that the seeded quaternion enters the rigid-body state properly rather than
  being overwritten on the first substep.

### 6. The rosette budget — what actually draws the flower

The owner's acceptance measure — "an attack bit should rise up from the bowl and
descend again in a triquetra-like shape" — is a **rosette**, and this criterion
pins down what governs it.

- **(a) The dish already draws one.** With the in-plane force budget cleared
  (drive and traverse resistance severed, so the only in-plane force is gravity
  on the dish) an inward-biased rip traces a rosette with **excursion 1.418 and
  2.32 petals**.
- **(b) The petal count is the predicted one.** It is the apsidal ratio the
  dish's own potential predicts, `κ/Ω = √(3 + BOWL_PROFILE_EXP) = 2.35`, matched
  to 1%. Petal count is a property of the **dish**; excursion is a property of
  the **launch** — a near-tangential rip and an inward one draw the same number
  of petals at different depths (1.209 vs 1.418 excursion, 2.33 vs 2.32
  petals). That separation is what makes this a geometry check rather than a
  coincidence.
- **(c) Traverse resistance at `C_ROLL = 0.085` erases it.** Excursion collapses
  to 1.000 and the apoapses vanish. Gated as a MEASURED FACT, not a target: the
  phases that turn the drive on have to keep (a) green while doing it, and this
  is the number that tells them when they have not.

### 7. No regression

- With `LOAD_TRANSFER = 0` the engine is byte-identical to the pre-Phase-1
  model — the whole mechanism is behind one flag.
- With it ON at the **shipping** stadium the change is bounded and benign: load
  factors stay under 1.21 at realistic speeds, and both Tier-0 references still
  resolve by the same cause with spin life within 15% (A: topple 39 → 40 s,
  B: sleep_out 95 → 98 s).

---

## Self-tests

Each severs one mechanism and asserts the criterion covering it goes red. The
gate exits 2 — scorer corruption, not criteria failure — if a severed mechanism
still passes.

| # | severed | must fail |
|---|---|---|
| S1 | `surface_load_factor` pinned to 1.0 | crit 3 (lean/N ratio collapses to 1.0 against a load factor of 1.2) |
| S2 | `Body` drops `lean_deg`/`lean_az_deg` again | crit 5 (seeding AND behavioural liveness) |
| S3 | `dish_slope` forced flat | crit 6a (a flat dish cannot make petals — guards against passing on a detector artefact rather than real orbital shape) |

---

## Explicitly NOT covered here

- **The flower under a live drive.** Criterion 6 measures the rosette with the
  in-plane force budget cleared. Turning the drive on and keeping the flower is
  Phase 2 (stadium geometry) and Phase 5 (calibration) work — see the handoff
  `docs/handoffs/2026-08-05-phase-1-normal-force-and-alignment.md` for the
  measured force budget that decides it.
- **`K_DRAG_RESID` dropping to the analytic 7.07e-5.** That is only valid once
  traverse resistance carries the decay by default, and `C_ROLL > 0` cannot be
  a default while its translational half over-damps the orbit (criterion 6c).
- **Deleting `contact_tilt_factor` / `K_SURF_TILT` from the source.** Criterion 4
  establishes they should go; they stay in the file while `LOAD_TRANSFER` is off
  by default, because `LOAD_TRANSFER = 0` is what keeps the engine
  byte-identical for every other gate. They are dead the moment the flag flips.
- **Unloading into flight.** The load factor is clamped at 0 rather than
  launching the body ballistically off a convex crest. Real, not modelled, and
  the existing vertical-DOF substrate is where it would live.
