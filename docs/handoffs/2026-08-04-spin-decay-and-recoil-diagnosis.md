# Spin decay + recoil: diagnosis and remediation plan

**Date:** 2026-08-04
**Status:** DIAGNOSIS COMPLETE — remediation NOT started, needs owner sign-off
**Trigger:** direct playtest feedback (paraphrased): battles are unnaturally long and
consist mostly of tops "rubbing" rather than recoiling; RPM decay feels linear and
indifferent to bit type; real matches resolve in ~90 s and in Arc's bowl would resolve on
the first couple of hits by ring-out.

This doc records a measured diagnosis so a future session does not have to re-derive it.
Every number below was measured on this machine against the checked-in Tier-0 fixtures
(`props.json` = PagodaCalm, `props_ref_b.json` = THE FIST), at 8000 rpm launch unless
stated. Nothing in `sim/` was changed to produce them — all runs used per-run parameter
overlays.

---

## 1. Summary

Three reported symptoms — bit-independent decay, wrong decay curve shape, and multi-minute
battles that time out — plus the performance problem investigated separately, all trace to
**one root cause**: the mechanism that should produce realistic spin decay is structurally
unreachable, and a bit-independent aerodynamic term was scaled up to cover for it.

The owner's hypothesis that these are one problem rather than several is confirmed.

---

## 2. The causal chain

1. **Drilling friction is gated off.** `battle.py`'s tip-contact model zeroes the drilling
   (pivot) friction term above `THETA_FLUSH = 0.03 rad` (1.72°) of lean:

   ```python
   if lean_here >= 0.03:      # tipcontact.THETA_FLUSH
       a_eff = 0.0
   else:
       a_eff = min(b.tip_r_flat, A_PATCH_MAX_MM) * (1.0 - lean_here / 0.03)
   ```

   Measured: a launched PagodaCalm settles at **~20° lean** and stays there. Drilling is
   active in **3.3% of frames (50 of 1501)**, all within the first ~1 s.

   It is *doubly* strangled: `A_PATCH_MAX_MM = 1.0` also caps the patch below the part's
   real facet radius (`tip_r_flat = 4.34 mm` for PagodaCalm).

2. **Remaining tip friction cannot drain spin.** With drilling off, Coulomb friction acts
   at the rim point with a lever of a few mm about the spin axis. `battle.py`'s own
   comment records discovering exactly this: *"with tip friction as the only drain, a
   launched top's spin barely decayed over 300s."*

3. **Aero was scaled up to compensate.** `K_DRAG_RESID = 6.0e-4` is **8.5x** `K_DRAG =
   7.0736e-05` — the Unit-1 constant that was originally the *entire* decay budget. The
   "residual" is larger than the total it is a residual of.

4. **Consequences of aero carrying the budget.** Measured drain split (solo, 8000 rpm):

   | | 1 s | 2 s | 5 s | 10 s |
   |---|---|---|---|---|
   | aero share of total spin drain | 96.1% | 95.5% | 93.5% | 95.2% |

   Aero is `dω/dt ∝ -ω²` and **bit-independent**. Therefore:
   - bit/tip choice can influence at most ~5% of decay → "bit type doesn't matter"
   - the curve is `1/ω` linear in `t` (verified: `d(1/ω)/dt` constant ≈ 0.0009) → 50% of
     launch RPM gone in **1.3 s**, then an endless low-RPM tail

5. **Dead spin starves recoil.** Collision impulse is `J = -(1 + e_eff) * v_rel_n * m_eff`
   — proportional to closing velocity. Travel speed comes from spin via the contact
   channel, so collapsed spin ⇒ collapsed closing velocity ⇒ collapsed impulse.

   Measured Δv imparted per collision (P1, 20 s battle, 31 collisions):

   | | Δv |
   |---|---|
   | median | **8.3 mm/s** |
   | p75 | 33.6 mm/s |
   | max (launch clash) | 707.6 mm/s |

   **84% of collisions impart ≤50 mm/s; only 2 of 31 exceed 200 mm/s.**

   Separation after a hit shows the pocket forming:
   ```
   t=0.11  Δv=708 mm/s   centre distance  58.8 -> 201.4 mm   (real separation)
   t=7.00  Δv= 69 mm/s   centre distance  54.2 ->  60.9 mm   (never leaves)
   ```

6. **Spin cannot convert to knockback.** Tangential friction in the collision is
   `Jt = -MU * J * slip/sqrt(slip² + λ²)` — proportional to `J` (the Coulomb cone). With
   no normal impulse there is no tangential fling regardless of rim speed. The only
   spin→knockback path is the gear-tooth term at `K_LOBE_SPIN = 0.004`, which converts a
   2094 mm/s rim speed (8000 rpm x 25 mm) into **8.4 mm/s** of closing velocity.

7. **Rubbing pins the substep gate.** Tops that never separate sit inside the contact
   broad-phase: the gate fires on **79.6% of frames** while only **3.1%** have real
   contact, forcing ~480 substeps/frame vs solo's ~20. A 20 s two-body battle costs
   **23 s wall (0.87x realtime)** against solo's **1.45 s (13.8x realtime)**.

8. **Which causes the timeout.** `arc_pipeline.py` runs matches at `t_max = 300 s`;
   `PipelineClient.gd` had `TIMEOUT_S = 300.0`. A match running to the wire costs ~350 s+.
   Matches usually end early on topple/ring-out, which is why this failed only
   intermittently. *(Fixed 2026-08-04 — see §6.)*

---

## 3. Validation against real measurements

`Calibration Data/SwitchPro/` contains a friction-torque decay model anchored to real
measured mass/inertia/μ. Two independent checks:

**SwitchPro's law reverse-engineered exactly.** Their sheet uses `τ = μ·N·r_eff`:
```
Cobalt Dragoon: μ=0.135, m=47.8 g, r_eff=1.5 mm
  computed τ = 94923      sheet says 94923.47    MATCH
  computed α = 6.070      sheet says 6.069998    MATCH  (rad/s²)
```
Their decay is **constant-torque linear**: `Plot FrictionInertia.csv` is linear to
machine precision (slope sd = 0.0000) at **−97.96 rpm/s**.

**Arc's own drilling law lands on the measured value.** Using Arc's `τ = (2/3)·μ·N·a`
with PagodaCalm's *real* facet radius rather than the 1.0 mm cap:
```
a = 1.0 mm  (current cap)     ->  -24.0 rpm/s
a = 4.34 mm (true facet)      -> -104.2 rpm/s     vs SwitchPro measured -98 rpm/s  (6%)
```
Current sim effective early rate: **~-2095 rpm/s** (8000 -> 3810 rpm in 2 s).

**The physics already in the code is correct.** It is capped to ~24% and backfilled with
an ω² term that has the wrong shape and no bit dependence.

---

## 4. Why this cannot be fixed from the tuning panel

Tested directly. No exposed dial reaches the mechanism:

| Lever | Range tested | Effect on decay |
|---|---|---|
| `K_DRAG_RESID` | 6e-4 → 0 | early/late slope ratio never approaches 1.0 (best ~6) |
| `MU_TIP_SCALE` | 1 → 20 | **none** (mean −67.0 vs −67.1 rpm/s) |
| `A_PATCH_MAX_MM` | 1.0 → 1.5 | **none** (−492.4 vs −492.2) |

`MU_TIP_SCALE` and `A_PATCH_MAX_MM` are inert *because* the `THETA_FLUSH` gate zeroes
`a_eff` before either is consulted. This is a code change, not a config change.

---

## 5. Proposed remediation (NOT started — needs sign-off)

Ordered by dependency. Each phase should land with its own gate evidence.

### Phase A — decay: make drilling reachable
The `THETA_FLUSH = 0.03 rad` gate models a *perfectly rigid* facet that unloads onto its
rim the instant it tilts. Real tips are compliant: Hertzian contact has finite patch area
at any lean, and a leaned flat tip rides a *rim* patch, not a point. Options to evaluate
(in `tipcontact.py` first, per the standalone-gating precedent):
- retain a lean-dependent but non-zero patch past `THETA_FLUSH` (elliptical rim contact)
- derive `a_eff` from tip geometry + load rather than a fixed `A_PATCH_MAX_MM` cap
- re-anchor `A_PATCH_MAX_MM` to the measured `Bit Diameter` column SwitchPro already
  publishes (~1.5 mm effective radius for the bits in their catalog)

Then drop `K_DRAG_RESID` to a genuine aero residual. **Target:** near-linear decay,
−98 rpm/s order, spin life ~70–110 s, with slope proportional to μ and patch radius so bit
choice is load-bearing.

### Phase B — recoil: spin→knockback conversion
`K_LOBE_SPIN = 0.004` was honestly refit down from 0.015 during the RPM-ceiling pass, but
against a sim whose tops were already spin-starved. Re-derive once Phase A restores
realistic spin. The physical question: two rims meeting at ~2000 mm/s relative surface
speed should produce large separation forces even for smooth contours (wedging, contour
interlock, lean-induced normal load) — the current model only produces them via contour
slope.

**Do not tune Phase B before Phase A lands** — its input is currently collapsed, so any
fit made now would be fitted to the bug.

### Phase C — re-measure performance
The perf picture changes in **both** directions and is currently untested:
- battles should get *cheaper* (fewer rubbing contacts, faster resolution)
- solo gets *more expensive* — realistic decay keeps spin high, which raises substep
  counts (measured: a 40 s solo went 2.1 s → 12.6 s as drag was reduced)

Re-measure before deciding whether the contour-test/dynamics split (§7) is still worth
building.

### Validation methodology (important)
Colliding tops are **chaotic** — measured directly: path deviation vs a fine-substep
reference is *non-monotonic* (an 8° substep cap lands closer to the 1° reference than a 4°
cap does). **Path comparison is not a valid accuracy metric here.** Use distributional /
behavioural observables, as the RPM-ceiling pass correctly did:
- time-to-resolution, ring-out rate, hits-per-battle
- collision impulse distribution
- RPM-at-30s split by bit type
- `telemetry.py` tells (parked fraction, revolutions, radial occupancy)

These are also exactly the observables an Insight device + phone video would ground,
so the calibration hardware and the realism gate want the same numbers.

### Gates affected
`score_tipcontact.py` (7 criteria vs closed-form physics + a 1e-15 parity criterion
against `battle.py`'s scalar port), `score_drive.py`, `score_solo.py`, `score_stadium.py`,
`score_collision.py`, `score_wall.py`, `score_airtime.py`, `score_quake.py`. Spin life and
recoil feed essentially everything. `tipcontact.py` is gated standalone against closed-form
physics — that gate must be re-derived *first*, before game code changes, matching how the
model was originally landed.

---

## 6. Landed 2026-08-04 (contained, no physics change)

- **`PipelineClient.gd` `TIMEOUT_S` 300 → 1200 s**, with the arithmetic documented inline.
  Fixes the intermittent "pipeline timed out" directly.
- **`battle.py` hot-path micro-optimisations**, verified **bit-identical** across 6
  scenarios (solo 8k/20k/0rpm, battle 8k/mixed/box) by SHA-256 of the canonicalised
  trajectory: `_tip_consts()` resolves 4 run-constant params once instead of via `getattr`
  on each of ~1.2M `_contact_torque_force` calls; the `rot_fwd`/`rot_inv` closures are
  inlined at their 4 use sites. **~1.07x faster.**

  Note: the `Fg_body` rotation is deliberately written out in full rather than
  algebraically reduced — at `q = identity` (every launch frame) the reduced form yields
  `-0.0` where the summed form yields `+0.0`, which is observable in the serialised
  trajectory. There is a comment saying so; do not "simplify" it.

  The profile-based estimate for these was ~19%; the real figure is ~7%. cProfile's
  per-call overhead inflates the apparent cost of many-small-calls functions — treat its
  `tottime` on such functions as an upper bound.

---

## 7. Separately identified, not yet built

**Contour-test / dynamics split.** The contact gate refines the *entire RK4 rigid-body
integration* (4 torque evaluations with full quaternion math, 52% of runtime) when what
actually needs fine sampling is the *contour collision test* (an `r_theta` lookup and a
distance check). Sub-sampling only the cheap test between coarse RK4 steps was sized at
~5x. **Owner has greenlit the approach**, but §5 Phase C should re-measure first — the
physics fix may shrink or grow the win.

Also available and unbuilt: a closing-velocity broad-phase (measured 79.6% → 52.0% of
frames gated, still a conservative bound); and `b.q`/`b.omega_body` are stored as numpy
arrays while the entire hot path uses scalar tuples, costing ~1.8M `np.array` calls plus
matching `tuple()` conversions per battle.

---

## 8. Reproducing

Scratch scripts used for this diagnosis were session-local. The measurements are
reproducible with per-run parameter overlays on `battle.simulate_battle` — no repo state
is required beyond `props.json` / `props_ref_b.json` and, for §3,
`Calibration Data/SwitchPro/` (local, gitignored).
