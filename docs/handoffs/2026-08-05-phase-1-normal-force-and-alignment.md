# Phase 1 — normal force rooted, alignment falsified, flower re-diagnosed

**Date:** 2026-08-05
**Gate:** `sim/score_alignment.py` — 7/7 PASS + 3 self-tests.
**Predecessors:** `docs/handoffs/2026-08-05-phase-a-landed-and-next-steps.md`
(its §0 mandate still holds) and
`docs/handoffs/2026-08-05-slope-contact-frame-measurements.md`.
**Read this before Phase 2.** Its §3 conclusion — that the flower is blocked on
spin-axis alignment — is **wrong**, and §4 below replaces it with the measured
mechanism.

---

## 1. Headline

| roadmap claim | verdict |
|---|---|
| Normal force is quasi-static and needs load transfer | **Confirmed and fixed.** Load factor now reaches 2.84 on a fast orbit; it was a hard 1.0 before. |
| `K_SURF_TILT` asserts an alignment nothing makes true | **Confirmed** — and the assertion is wrong by a factor of **49**, not merely underived. |
| Load transfer should make alignment emerge, so `K_SURF_TILT` can be deleted | **FALSIFIED.** It moves the alignment ratio 0.0156 → 0.0194. Reaching 0.95 needs ~50×, and no physics available at battle rpm supplies it. |
| Launch tilt is missing and is the most behaviour-defining launch DOF | **Confirmed and added.** |
| The flower needs a drive direction that rotates with the top's precession | **FALSIFIED.** The dish already draws a 2.32-petal rosette. The flower is erased by the IN-PLANE FORCE BUDGET. |

Everything ships **default-off** (`LOAD_TRANSFER = 0`), same staging as
`SLOPE_CONTACT_FRAME` / `C_ROLL` / `D_RIM_MM`. §6 sizes the flip.

---

## 2. What landed

| change | file | default |
|---|---|---|
| `dish_curvature(r, params)` — z"(r) | `battle.py` | — |
| `surface_load_factor(b, params, vcx, vcy)` — N from the surface constraint | `battle.py` | `LOAD_TRANSFER = 0` (off) |
| `normal_force` rewritten (was dead code asserting the quasi-static form) | `battle.py` | — |
| `load` threaded into `_contact_torque_force` / `_rotational_torque` | `battle.py` | `1.0` = previous behaviour, exactly |
| launch attitude `lean_deg` / `lean_az_deg` | `battle.Body` | `0.0` = identity quaternion, exactly |
| launch-attitude request schema + "Launch tilt (deg)" slider + tilted setup ghost | `arc_pipeline.py`, `Main.gd` | 0.0 |
| `sim/score_alignment.py`, `docs/alignment-acceptance-criteria.md` | new | 7/7 |

Verified byte-identical to `645064c` at defaults (trajectory hash, needle/flat ×
frame-off/frame-on).

### The rooted normal force, in one block

```
N = m·(a·n̂ + g·n_z)                       Newton, projected onto n̂ (friction is tangential)
z_com" = z"(r)·ṙ² + z'(r)·r̈,  r̈ = a_r + v_φ²/r      the surface constraint
⇒ a·n̂  = (z"·ṙ² + z'·v_φ²/r)/√(1+z'²)     the in-plane a_r CANCELS EXACTLY
⇒ load = 1 + (z"·ṙ² + z'·v_φ²/r)/g
```

The `a_r` cancellation is what makes this well-posed: `N` feeds the friction
force, and if it depended on the friction force every substep would need an
implicit solve. It does not — `N` depends only on position and velocity.
Criterion 1 checks it against a numerically twice-differentiated COM path
(worst relative error 0.004 over 596 samples), so the algebra is verified
independently of the derivation.

---

## 3. Why alignment cannot happen, quantitatively

On a steady orbit the spin axis has to precess at the orbital rate to track the
surface, and the only thing driving it is the ground reaction's pivot torque:

```
θ / β  ~  h·N / (I₃ · ω · Ω_orbit)
```

Measured on a **cone bench** (constant, exactly-known surface tilt; every
dissipative channel severed so the orbit is exactly circular):

| rpm | θ/β, LOAD_TRANSFER=0 | θ/β, LOAD_TRANSFER=1 |
|---|---|---|
| 4000 | 0.0333 | 0.0417 |
| 8000 | 0.0156 | 0.0194 |
| 16000 | 0.0076 | 0.0094 |

Two things fall straight out and are both gated (criterion 4):

- **Doubling spin halves the lean** (measured 2.15, 2.06). Alignment is not a
  property of the surface — it is a property of how fast the top is spinning.
- **`K_SURF_TILT = 0.95` overstates the ratio by 49×** at 8000 rpm. Load
  transfer moves it 25%, where ~6000% would be needed.

A top at battle rpm on a bank genuinely stays world-vertical. That is correct
physics. The ratio does climb as spin decays, which is the late-life lean growth
the sim already shows.

**Bonus check worth keeping (criterion 3):** the settled lean is *exactly*
proportional to N. lean(LT=1)/lean(LT=0) measures 1.253 / 1.242 / 1.238 across
the spin range against a load factor of 1.2000. One number validates both the
load-factor formula and its dynamical role, and no grip scalar could ever pass
it.

---

## 4. The flower: the real mechanism

**The dish already draws one.** Sever the in-plane force budget (drive and
traverse resistance off, so the only in-plane force is gravity on the dish) and
the canonical rip traces a clean rosette:

| launch | excursion | petals |
|---|---|---|
| near-tangential (canonical) | 1.209 | 2.33 |
| −100 mm/s radial | 1.303 | 2.33 |
| −150 mm/s radial | 1.418 | 2.32 |
| −250 mm/s radial | 1.771 | 2.29 |

**The petal count is a geometric invariant of the dish** — it is the apsidal
ratio its own potential predicts, `κ/Ω = √(3 + BOWL_PROFILE_EXP) = 2.35`, matched
to 1% and unchanged by the launch. **The excursion is a launch DOF** — it is the
eccentricity the rip puts in. That is a triquetra, and it is the owner's
acceptance measure.

So the predecessor's "18 stadium geometries never exceed excursion 1.04" was
measuring the *drive*, not the dish.

**What erases it is the in-plane force budget.** Two numbers:

| force | magnitude | vs the dish's restoring accel at mid-radius (1360 mm/s²) |
|---|---|---|
| traverse resistance, `c_roll = 0.085` | `c_roll·g` = **833 mm/s²** | 61% |
| wheel drive, `μ·N` (rim contact, frame on) | **1300–2000 mm/s²** | 96–147% |

Measured directly: `c_roll = 0.085` **alone**, with the drive severed, collapses
excursion from 1.209 to **1.000** and kills every apoapsis. Turning the drive on
then pumps the orbit monotonically outward to the boundary and pins it there.

`c_roll = 0.085` is exactly the Phase-A value, calibrated **from spin life
alone**. Its translational half (`traverse_force`, added the previous day) uses
the same coefficient by construction — physically right, but nobody had checked
what 0.085 does to an orbit. It over-damps it by roughly an order of magnitude.

Criterion 6 gates all three facts, so the phases that turn the drive on cannot
quietly re-break the flower.

### What this implies for the drive

The wheel drive's ceiling is `a_c·ω` = 3.64 m/s at 8000 rpm for PagodaCalm's
measured 4.34 mm facet, and it accelerates toward it at `μ·g·load` ≈ 2 m/s² —
so it *reaches* it in ~1.5 s. The bowl can hold `√(g·sinβcosβ·r)`, and
`sinβcosβ ≤ 0.5` for any slope, so containing 3.64 m/s needs a **1.9 m** stadium.
No dish geometry fixes this. Either `a_c` is smaller than the rigid-facet model
says (the owner's spinning-coin rattle, Phase 4 — a rattling tip's *average*
contact offset is well under `r_flat`), or `μ` is, or the drive is not sustained
in one direction. That is Phase 4/5 work; it is not a stadium problem, which is
worth knowing before Phase 2 resizes anything.

---

## 5. Launch attitude

`lean_deg` (angle off the WORLD vertical — the launcher is held in the room, not
normal to the dish) and `lean_az_deg` (world azimuth the axis tips toward, 0 = +x).
Passed through verbatim by `match.py`/`arc_pipeline.py`, so no pipeline
conversion was needed. Godot exposes the magnitude as a slider and ties the
azimuth to the aim direction; the setup ghost stands at its launch attitude.

Two behavioural notes from measurement:

- The tilt is **gyroscopically conserved** on a frictionless bench (8.0° held at
  7.8–9.0° over 10 s) but **decays fast under the full frame-on model with
  `c_roll = 0.085`** — 20° → 4.6° in 3 s, and while it is large the top brakes
  almost to a standstill (446 → 1 mm/s) before re-accelerating as the tilt
  decays. That bistability is the same pocket-park the predecessor doc reports,
  seen from the launch side.
- At `c_roll = 0.01` the tilt persists at its launched value for the whole run.
  So how live this DOF feels is decided by the same force budget as §4.

---

## 6. Sizing the default flip

`LOAD_TRANSFER = 1` was run against the full 17-gate suite. **Four root
failures**, all real re-anchors, plus three umbrella cascades:

| gate | criterion | what happens | why |
|---|---|---|---|
| `score_stadium.py` | 3 (slope grip binds) | `div = 0.0 mm` | **Expected and correct.** It gates `K_SURF_TILT` as load-bearing; the flag deliberately retires it. This criterion has to be *replaced*, not retuned — criterion 3/4 of `score_alignment.py` is its successor. |
| `score_wall.py` | 6 (transverse torque) | on = 0.03°, off = 0.54° (reversed) | Load transfer changes the pivot torque during the strike; needs re-measuring, not a threshold nudge. |
| `score_drive.py` | 7 (point anchoring) | life_ratio 1.92 vs ≥ 2.0 | 4% short — a genuine re-anchor with a measured base. |
| `score_quake.py` | 4 (energy honesty) | proportionality ratio 0.81 | The quake drain's expected payment shifts with N. |
| `score_airtime.py` 7 / `score_box_stadium.py` 5 / `score_quake.py` 6 | umbrellas | — | Pure cascade of the above. |

`contact_tilt_factor` and `K_SURF_TILT` therefore stay in the source for now.
They are dead the moment the flag flips, and criterion 4 is the evidence that
they should.

**Recommendation: flip them all together.** `SLOPE_CONTACT_FRAME`, `C_ROLL`,
`D_RIM_MM` and `LOAD_TRANSFER` are all staged off, all from the same initiative,
and all four change the same observables. Re-anchoring four gates once for the
whole set is one job; re-anchoring for each flag separately is four. The blocker
on the whole set remains the one the predecessor named: with the frame on, a
flat bit rings out of the shipping stadium in 1.8 s at 8000 rpm, and §4 above
says that is a drive-ceiling problem rather than a stadium-size one.

---

## 7. Reproducing

`.venv/bin/python`. `sim/score_alignment.py` runs standalone in ~90 s and
contains every bench used above:

- `cone_params()` / `cone_lean()` — the constant-slope, dissipation-free bench
  behind §3.
- `flower_params()` / `FLOWER_LAUNCH` / `RIP_IN` — the enlarged bowl behind §4.
- Toggle the whole mechanism with `LOAD_TRANSFER` in `sim/params.py`, or via
  `clone_params`.

`sh sim/run_gates.sh` is the full suite (~13 min on this machine).
