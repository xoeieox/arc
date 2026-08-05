# Unified tip-contact model — Acceptance Criteria

`sim/tipcontact.py` is a standalone, first-principles tip-contact model: ONE
regularized Coulomb friction law acting at a geometrically exact contact point,
applied to BOTH the center of mass (translation) and rotation. It is Phase A of
the tip-physics initiative — the eventual replacement for `sim/battle.py`'s
split model, where the slip-friction force is consumed only as a torque
(`_rotational_torque`) and COM travel comes from a separately hand-tuned "drive
channel" with per-tip-type saturation constants. This doc gates the model **in
complete isolation from Arc's game logic** — flat infinite ground plane,
quasi-static contact (no bounce/liftoff), synthetic geometry only, no bowls, no
aero drag, no game code — before Phase B (the battle.py swap, a separate
initiative) builds on it. All gate runs integrate through the already-gated
`sim/rigidbody.py` full-state path (`rk4_step`, 11-float state including COM
translation) with `tipcontact.make_torque_force_fn` supplying forces — the same
composition battle.py will eventually use.

Same spirit and format as `docs/rigidbody-acceptance-criteria.md`: numbered
criteria with concrete thresholds anchored to closed-form physics wherever a
closed form exists, self-tests that must catch a deliberately-broken scorer
(exit 2), exit 0 iff all criteria pass. `sim/score_tipcontact.py` implements
this doc.

The validation ladder is the project owner's experiment, near-verbatim: spin a
uniform sphere about a horizontal axis and it rolls off like a wheel; tilt the
spin axis progressively toward vertical and travel shrinks toward zero; then
vary the tip shape and watch needle/ball/flat behavior differentiate from
geometry + friction alone — no per-type tuned constants anywhere in the model.

---

## The model (what is being gated)

Surface: a flat circular **facet** of radius `r_flat` truncating a sphere of
curvature radius `r_curv` centered on the body axis (the surviving spherical
**zone** continues outward from the facet rim); facet half-angle
`alpha_f = asin(r_flat/r_curv)`. This matches what `analyze.py::tip_metrics`
already measures from real bit meshes (`tip_r_flat_mm`, `tip_r_curv_mm`). A
uniform sphere is the degenerate case `(r_curv=R, r_flat=0, com_h=R)` — the
sphere ladder validates the exact code path ball tips use.

Exact lowest-point contact solve at lean angle θ:

- `θ < alpha_f` — downhill point of the facet **rim**: body-frame offset
  `r_flat`, height `-com_h`. (A flat tip tips onto its edge; the COM initially
  *rises*, `h'(0) = r_flat > 0` — flat-tip metastability emerges for free.)
- `θ >= alpha_f` — the zone point `C + r_curv·down`, where
  `C = (0, 0, r_curv·cos(alpha_f) − com_h)`: body-frame offset `r_curv·sinθ`.
- `θ >= lean_max` — the body has rolled past the modeled surface: topple;
  the caller terminates (the force function itself stays total).

The contact point is C⁰ and the COM height `h(θ)` is C¹ across `alpha_f`
(both one-sided derivatives equal `r_curv·sin·cos(alpha_f) − com_h·sin(alpha_f)`;
criterion 1 checks this numerically). Horizontal contact offset is therefore
`max(r_flat, r_curv·sinθ)` — note `battle.py`'s heuristic is
`min(tip_r_flat, tip_r_curv·sin(θ+LEAN_0))`, which corresponds to a *different*
surface (a cap pinned at an outer rim). See Phase-B notes below.

Forces (all derived, zero tuned gains): quasi-static normal force `N = m·g`;
normal-reaction pivot torque `r_c × N·ẑ` about the COM; regularized Coulomb
sliding friction from the **full** slip `v_slip = v_com + ω × r_c` (horizontal
projection), applied to the COM *and* as the torque `r_c × F`; drilling
friction `τ = −(2/3)·μ·N·a_eff²·ω_z/√((a_eff·ω_z)² + Λ²)` over the facet patch,
`a_eff(θ) = max(0, r_flat − r_curv·sinθ)`. The `v_com` term in slip is exactly
what battle.py's rotational path omits — without it, a sliding non-spinning
body slides forever (criterion 2b / self-test S3 is built on this).

Declared approximations (Phase A): quasi-static `N = m·g` (the untracked
vertical-channel energy is ~1e-5 relative at gate scales and exactly zero on
the sphere ladder, where `h` is constant); drilling and rim-sliding friction
superposed rather than solved as one combined patch integral (exact combined
form is elliptic; near `θ ≈ alpha_f` this can double-count spin drain by up to
~1.7× — gate margins absorb it).

---

## Criteria (all must pass)

Sphere runs: R=10 mm, m=10 g, I=(2/5)mR²=400 g·mm² exactly, μ=0.3, Λ=5 mm/s,
dt=0.2 ms (set by regularized-stick stiffness `μN(1/m + a²/I)/Λ ≈ 2060 s⁻¹`,
not accuracy — see `tipcontact.suggested_dt`), 0.3 s.
Leaned-top runs: m=44.6 g, I=(8500, 8500, 15680) g·mm², com_h=8 mm, μ=0.135
(Tier-0-scale numbers; synthetic, not derived from any design).

**1. Geometry exactness and continuity.**
(a) Sphere degeneracy: for 100 random unit quaternions, the world-frame
contact point equals `COM − R·ẑ` within 1e-9 mm (the solve collapses to
"center + R·down" at every orientation — this is why `lean_max=π` for
spheres). (b) Facet/cap transition: contact point continuous across
`θ = alpha_f` and `h(θ)` continuous with one-sided derivatives matching, to
1e-6 (finite-difference limited). (c) The contact point lies ON the ground
plane in both regimes (world height of contact = −h(θ) to 1e-9), and a leaned
flat tip contacts at rim offset `r_flat` with `h(0) = com_h`.

**2. Sliding→rolling sphere — magnitude AND direction.**
(a) Spin-release: ω₀=100 rad/s about a horizontal axis, v₀=0. Angular momentum
about the contact line is conserved for ANY horizontal force acting at the
ground plane — so `v_final = (2/7)·ω₀·R` holds independently of the friction
law's regularization, and the tolerance can be tight: within 1% of prediction,
with direction cosine vs the closed-form vector `(2/7)·R·(ω₀ × ẑ)` > 0.999
(a sign error anywhere flips it to ≈ −1). Time-to-roll within 3% of
`2ω₀R/(7μg)`, measured Λ-aware (first crossing of `|v_slip| < Λ/2` — the
regularized approach to rolling is exponential with rate `(7/2)μg/Λ`, smearing
the crossing by ~1-2 ms). (b) Slide-no-spin: v₀=1000 mm/s, ω₀=0. `v_final`
within 1% of `(5/7)·v₀`; spun-up ω_final axis along `ẑ × v̂` with cosine
> 0.999. This case is the unique differentiator for the `v_com` slip term:
a torque-only model (today's battle.py) predicts an eternally sliding sphere.

**3. Tilt sweep — the owner's experiment, verbatim.**
Spin axis tilted θ ∈ {90, 75, 60, 45, 30, 15, 5, 0}° from vertical, ω₀=100
rad/s, v₀=0. For a uniform sphere the prediction `v_final(θ) = (2/7)·ω₀·R·sinθ`
is EXACT, not approximate: the contact point sits under the center at every
orientation, so the vertical spin component contributes zero slip
(`ω_v × r_c = 0`), friction torque is purely horizontal (with `r_flat=0` there
is no drilling patch), so ω_vertical is conserved; and isotropic I kills every
gyroscopic coupling term identically. PASS if every sweep point lands within
`max(1% of prediction, 0.5% of full scale)` (mixed tolerance because the
prediction → 0 at θ=0), travel direction along `ω_h × ẑ` (cosine > 0.999,
skipped at θ=0), vertical-spin relative drift < 1e-3 per point, and `v_final`
strictly monotone in θ. This exactness is sphere-specific — it validates the
code path, and deliberately does NOT generalize to real tips.

**4. Spin-in-place and the drilling closed form.**
(a) Ideal point (`r_flat=0`, needle `r_curv=0.5`), pure vertical spin 300
rad/s, 10 s: COM displacement < 1e-6 mm and relative spin loss < 1e-9 — an
ideal point on its axis has zero slip, zero patch, zero pivot torque: exact
equilibrium ("needles hold in place and spin forever"). (b) Upright
sharp-edged flat tip (`r_curv = r_flat = 4` — a fully truncated hemisphere,
`alpha_f = π/2`): spin-down is an exact LINEAR ramp
`ω̇₃ = −(2/3)·μ·m·g·r_flat/I₃` (≈ −10.04 rad/s² at gate scales) while
`a_eff·ω₃ ≫ Λ`; measured slope within 1%, COM displacement exactly 0. This
gates the (2/3) uniform-pressure patch factor directly. (c) Needle with real
facet (`r_flat=0.2`): 10 s spin loss within [0.90, 1.05]× the same formula's
bound (the floor proves the mechanism is actually on, not merely small) —
needles drain ~20× slower than flats by geometry alone (same μ).

**5. Precession and walking — rate AND direction, both spin polarities.**
Ball tip `(r_curv=2, r_flat=0, com_h=8)`, lean 0.15 rad, seeded at steady
precession. (a) μ=0 (pivot torque only), spins ±300 rad/s: precession rate
within 5% of `Ω = m·g·r_eff/(I₃·ω₃)` with **`r_eff = com_h −
r_curv·cos(alpha_f)`** — the effective pivot is the tip's *center of
curvature*, NOT the contact point: for this geometry the naive `com_h` lever
overpredicts by 33%, so the 5% band genuinely verifies the contact solve's
lever geometry, not just Euler's equations (already gated by
`score_rigidbody.py`; this formula reduces to its `r_com` form as
`r_curv → 0`). Sign of Ω must equal sign of spin for BOTH polarities — the
2026-07-13 gravity-pivot lesson: a gate that only checks `abs()` cannot catch
a sign bug. (b) μ=0.135: the top *walks* — COM velocity direction rotates at
the precession rate. Sign of the fitted velocity-direction rotation rate must
equal sign(spin); magnitude within 25% of Ω (measured ≈ 4% off; the wide band
absorbs friction-induced lean drift).

**6. Shape differentiation emerges from geometry alone.**
Identical body (m, I, com_h), identical μ=0.135, identical launch (lean 0.15
rad, spin 300 rad/s, v₀=0), 5 s, three tips:
needle `(r_curv=0.5, r_flat=0.2)`, ball `(5.0, 0.5)`, flat `(4.0, 4.0)`.
PASS if: early-life (first 2 s) COM path length orders needle < ball < flat
with ≥1.5× between neighbors (measured ≈ 3.3× and 2.4× — margins are not a
near-miss; the walk-speed scale is `ω₃·a_contact`, so geometry alone
separates them at identical μ); AND the flat tip's 5 s spin-loss fraction is
≥10× each rounded tip's (measured ≈ 60-200×), with each rounded tip losing
< 2% ("stamina tips" vs the draining "attack tip"). Deliberately NOT gated:
needle-vs-ball spin-loss ordering — both run near-rolling with sub-1% drains
whose ordering flips with lean/radius choices; it is not a first-principles
invariant, and pretending otherwise would be a hand-tuned near-miss.
Path is measured over the first 2 s because the flat tip's heavy drain (and
eventual walk-off toward topple) makes late-window path a race between its
early speed and its decay — early window isolates the mobility claim.

**7. Energy honesty — band and ledger.**
Reuses the trajectories from criteria 2a, 5b, and 6 (no extra runs). (i) Total
mechanical energy `KE_rot + KE_trans + m·g·h(θ)` never increases between
samples by more than 1e-5·E₀ (sphere runs; the ground constraint does no work
and `h` is constant) / 1e-4·E₀ (leaned runs; band covers the untracked
quasi-static vertical channel). (ii) Ledger closure: `|ΔE − ∫P_diss dt| ≤`
1e-3·E₀ (sphere) / 1e-2·E₀ (leaned), where `P_diss` is the model's own
exported `dissipation_power` (sliding `F·v_slip` + drilling `τ_z·ω_z`, both
≤ 0 by construction). Closure is the stronger check: the normal pivot torque's
rotational work must equal the PE exchange `−m·g·ḣ` exactly (it does, in both
contact regimes — including rim contact, where the contact-point migration
around the rim is horizontal), or the ledger drifts. Measured closure ≈ 2e-5.
Also (report-only, not a criterion): criterion 2a re-run at dt/2 must move
`v_final` by < ¼ of its tolerance — insurance that tolerances aren't masking
dt sensitivity.

**Self-tests (run before criteria; any pass-when-shouldn't is exit 2).**
S1 — a fabricated energy series with a mid-run increase must fail criterion
7's band check. S2 — μ=0: the sphere never rolls; criterion 2a's checker must
FAIL. S3 — severed COM coupling: a scorer-side wrapper that zeroes
`force_world` (i.e., exactly the pre-Phase-B battle.py behavior: friction as
torque-only) must FAIL criteria 2a AND 2b. S4 — severed drilling: a wrapper
zeroing the drilling torque must FAIL criterion 4b. S5 — severed traverse
torque must FAIL criterion 10's closed-form rate. S6 — severed traverse
*force* must FAIL criterion 12's coast-down rate. All wrappers live in the
scorer; the model has no test hooks.

---

## Changelog — 2026-07-19: Phase B landing (Contensou coupling + flush-facet patch + battle.py parity)

Three model changes landed while wiring this model into `battle.py`, each
driven by a measured failure of the previous form, all re-gated:

1. **Contensou-coupled spin/slide friction** (new criterion 9). The pure
   point-Coulomb law captured every battle top into the Euler-disk
   rolling-in-place attractor within seconds (measured: slip pinned at ≈Λ,
   force direction whirling at ~163 rad/s, net travel ~5 mm/s — the top
   reorients its spin axis through the contact point and parks). A real
   tip's finite patch cannot grip laterally while spinning fast —
   rotational slip dominates every patch point (the Contensou effect), so
   lateral force degrades to ~μN·|v|/(a_eff·ω) and translation
   symmetrically starves drilling. Both channels now share Padé-form
   saturations pinned to the exact uniform-pressure patch integral
   (deterministic quadrature in the gate; asymptotes exact, mid-range ≤20%,
   `KAPPA_TAU = 2.15` fitted). `a_eff = 0` reduces both forms to plain
   point Coulomb, so the whole sphere ladder is coupling-invariant.
2. **Flush-facet patch model** (`patch_radius` rewritten). The first form
   tapered the patch over the whole facet half-angle (tens of degrees),
   which wrongly applied patch lubrication to a *leaned rim contact* — a
   rigid facet is geometrically off the floor beyond the elastic flush
   angle (`THETA_FLUSH = 0.03` rad), where contact is the bare rim POINT
   with full Coulomb grip (the flat tip's wheel drive). The wrong taper
   killed flat-tip self-drive entirely (measured: upright glide-park).
   Also added `a_patch_max` (battle.py's `A_PATCH_MAX_MM` dial): the
   geometric facet analyze.py measures is not the load-BEARING patch —
   Hertzian flattening under ~0.5 N is sub-mm.
3. **battle.py scalar-port parity** (new criterion 8): battle's hot-path
   port must match this module to 1e-9 relative on random states, plus its
   one documented deviation (grip scales traction N, not the gravity-pivot
   term) must be exact linear N-scaling. The parity harness immediately
   caught a pre-existing `props.get(...) or default` bug in `battle.Body`
   that silently replaced a legitimate `tip_r_flat_mm = 0.0` (ideal
   point/ball) with the 1.5 mm default.

Phase-B knock-on discovered by the exact solve: a tip whose curvature
center sits ABOVE the COM (`r_curv·cos(α_f) > com_h`) is literally a
tippe-top — contact friction pumps lean and the body flips itself. Real
physics, but the old `TIP_R_CURV_DEFAULT_MM = 25.0` default put every
unknown-bit body in that regime; default now 8.0.

---

## Changelog — 2026-08-05: traverse resistance + compliant rim (criteria 10, 11)

Phase A of the spin-decay/recoil remediation
(`docs/handoffs/2026-08-04-spin-decay-and-recoil-diagnosis.md`). Two new
mechanisms, both **default-off** — `c_roll = 0.0` and `d_rim = 0.0` reproduce
the previous model bit-for-bit, so criteria 1-9 and the battle.py parity check
(criterion 8) are untouched and still pass unchanged. No game code was
modified in this landing.

**The measured problem.** Every force in the model dissipates through *slip*,
so all of them go silent at rolling. A top riding the rim of its tip finds
that rolling state and then coasts: measured on the Tier-0 PagodaCalm fixture,
contact slip collapses 3118 → 2.8 mm/s and, with aero disabled, spin parks at
6300 rpm draining −0.1 rpm/s **indefinitely**. The rigid flush-facet patch
(`THETA_FLUSH = 0.03` rad ≈ 1.72°) is zero at every lean a real settled top
holds (measured 20.9° for PagodaCalm, 5.3° for THE FIST), which removes both
the drilling drain *and* the Contensou coupling at the same time. A
bit-independent ω² aerodynamic term (`K_DRAG_RESID`, 8.5× the Unit-1 constant
that was originally the entire decay budget) was carrying the whole budget in
their place — which is why bit choice was inert and the decay curve had the
wrong shape.

Two hypotheses were tested and **falsified** — recorded so they are not
re-derived: (a) the settled lean is *not* the local dish slope (tops sit at
r ≈ 8-12 mm where the dish is 0.02-0.04°, so the 20.9° is genuine world lean);
(b) it is *not* a tippe-top PE inversion (PagodaCalm does measure
`r_eff = com_h − r_curv·cos α_f = −1.17 mm`, but at 20.9° it is in the **facet
regime**, α_f = 30.5°, where the contact solve never consults `r_curv` —
forcing `r_curv = r_flat` changes the trajectory not at all, and `h(θ)` is
restoring there).

**10. Traverse (rolling) resistance** (`traverse_torque`, opt-in `c_roll`).
Real rolling is never free: the contact sweeps around the tip's contact circle
of radius `a_c = contact_offset_body`, and each sweep loads and unloads the
material irreversibly. Dissipated power `= c_roll·N·|ω₃|·a_c` gives a
constant-magnitude resisting torque `τ = −c_roll·N·a_c·ω₃/√(ω₃² + Ω_reg²)`,
hence `dω₃/dt = −c_roll·N·a_c/I₃` — a **linear** spin-down, which is the shape
real decay has (an ω² law gives fast-drop-then-endless-tail instead). The
`a_c` lever is what makes bit choice load-bearing. Gated on: (a1) the torque
equals its closed form to 1e-12 across leans and spins; (a2) the resulting
spin-down is constant-rate (first-half/second-half ratio 1.000) within 10% of
the closed form — trajectory differencing alone *cannot* isolate this term,
since adding it changes spin and therefore the slip/drilling terms too, which
is why the exactness check and the linearity check are separate; (b)
`c_roll = 0` is bit-identical; (c) flat/needle drain ratio > 5× (measured
20.6×); (d) strictly dissipative for **both** spin polarities — a sign error
here would be a free-energy source no other criterion could catch, since every
other term dissipates through slip. Self-test **S5** severs the term and must
fail (a).

**11. Compliant rim patch** (`patch_radius(..., d_rim)`). A rigid facet
unloads onto a zero-area rim point; a real one is compliant, so past flush the
load is carried by an annular crescent of radial width `d_rim/sin θ` — thinning
like `1/sin θ` but never vanishing. With `d_rim > 0` the flush angle is
*derived* (`sin θ_f = d_rim/r_flat`) instead of the `THETA_FLUSH` magic
constant, and the branches meet continuously because `d_rim/sin θ ≥ r_flat`
exactly when `θ ≤ θ_f`. Gated on: (a) `d_rim = 0` reproduces the rigid form
exactly; (b) continuity across the derived flush angle, compared against the
**analytic slope** there (`−d_rim·cos/sin²` ≈ −47 mm/rad for the gate's
numbers) rather than a fixed epsilon tolerance, which would otherwise measure
the derivative rather than a discontinuity; (c) at a realistic 20° lean the
rigid form gives exactly 0 while the compliant form keeps a finite patch that
shrinks with further lean — the direct regression guard on the bug above.

**12. Traverse resistance — the translational half** (`traverse_force`,
same opt-in `c_roll`). `traverse_torque` charges hysteresis for the contact
sweeping around the tip's own contact circle (travel rate `|ω₃|·a_c`); the
contact *also* sweeps across the FLOOR whenever the body translates (travel
rate `|v_com|`), and the same loading/unloading cycle costs the same energy per
unit of contact travel. Charging only the rotational half is not a conservative
simplification — it leaves the Coulomb force at a rim contact as an **unopposed
wheel drive** (measured 2026-08-05, with the slope-relative frame on: the body
accelerates until slip reaches zero at `v = a_c·ω`, ≈3.6 m/s for a 4.34 mm facet
at 8000 rpm, against ≈0.79 m/s of stadium holding capacity). So
`F_roll = −c_roll·N·v_com/√(|v_com|² + V_ROLL_REG²)` — one coefficient, two
channels, no second dial. Gated on: (a) closed form — a body coasting on its tip
with μ=0 decelerates at exactly `c_roll·g`, a constant rate independent of speed
(measured 833.5 vs 833.6 mm/s²); (b) `c_roll = 0` leaves the force
bit-identical; (c) boundedness — with drive and resistance both live, travel
converges well below the unopposed rolling ceiling and near the closed-form
equilibrium `v = a_c·ω·(1 − k/√(1−k²))`, `k = c_roll/μ`; (d) strictly
dissipative in every travel direction, and accounted for in
`dissipation_power`.

The balance is a real consistency check on `c_roll`, not a second fit: the same
0.085 measured from **spin life** against the owner's ~77 s target gives
`k = 0.63` and hence `v = 0.22·a_c·ω` = **≈800 mm/s at 8000 rpm**, which is the
observed real-world travel scale for a wide flat bit. Two independent
observables, one coefficient.

Note this term is what criterion 10's own docstring warned about: trajectory
differencing cannot isolate a mechanism that changes the trajectory. Criterion
10's rate measurement now severs the translational half in both runs so the two
differ by exactly one mechanism (leaving it on roughly doubled the apparent
rate — measured −21.5 vs a predicted −10.3 rad/s²).

**Measured effect** (PagodaCalm fixture, `tipcontact.py` standalone, 8000 rpm):
at `c_roll = 0.085` spin life is 75-109 s against an owner-confirmed real
target of ~77 s, with a constant-torque linear backbone, and a needle/flat
stamina spread of ~11-20×. `c_roll` is a dimensionless hysteresis loss
fraction — a genuine Phase-C calibration target, not a feel dial.

**Known gap, not addressed here.** The decay curve is steep-then-gentle, while
real decay is gentle at high rpm (the owner's "burnout": too fast to get
traction — this is the Contensou coupling), steeper through the middle, then a
gentle finish. Reproducing the gentle start needs the patch to be large
relative to slip, i.e. near-flush contact. In reality the top stays
gyroscopically **upright** and the *stadium slope* is what produces rim
contact; in the sim the top leans on flat ground instead. Closing that gap is
the slope-relative contact frame (lean measured against the local dish normal
rather than world vertical) — already listed below as a known battle.py
approximation, and out of scope for a `tipcontact.py`-only landing since this
module has no dish geometry at all.

---

## Explicitly not covered here

- **The battle.py swap — LANDED 2026-07-19 (Phase B, same day).** The
  drive channel is retired, battle.py's `_contact_torque_force` is a
  parity-gated scalar port of this model (criterion 8), and every
  downstream gate was re-anchored — see this doc's Phase B changelog,
  `docs/drive-acceptance-criteria.md`'s rewrite changelog, and CLAUDE.md.
  battle.py keeps two documented layers on top of the pure model: grip
  (`contact_tilt_factor` scales the traction N; the gravity-pivot term
  keeps full m·g) and the flat-Earth contact approximation (lean is
  measured against the WORLD vertical, not the local dish normal).
  **Update 2026-08-05:** battle.py now *implements* a slope-relative contact
  frame (`surface_normal`, `SLOPE_CONTACT_FRAME`) but ships it OFF — the frame
  is correct and incomplete, and the rolling ceiling it exposes is larger than
  the stadium can hold. Measurements, three falsified fixes, and the decision
  that unblocks it:
  `docs/handoffs/2026-08-05-slope-contact-frame-measurements.md`. With the flag
  off the engine is byte-identical to the pre-change model, so criterion 8's
  parity (probed at the arena origin, where the frame reduces to this module's
  flat-ground solve) holds either way.
- **Liftoff, bounce, airborne.** Quasi-static contact only; the vertical DOF
  (Phase 2 airtime substrate) reconnects in Phase B.
- **Aero drag, bowls/dish geometry, two-body collision, wall strikes** — all
  battle.py physics, all out of scope; this doc certifies the tip-ground
  contact law only.
- **Calibration (Phase C).** μ per tip material, patch radii, rolling
  resistance against real measured behavior (video / SwitchPro data). The
  point of Phase A is that calibration then fits ~3 physically meaningful
  numbers instead of 39 heuristic dials.

---
