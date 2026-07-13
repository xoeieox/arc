# Rigid-body engine — Acceptance Criteria

`sim/rigidbody.py` is a new, generic rigid-body integrator (quaternion orientation +
body-frame angular velocity, Euler's equations, RK4 + adaptive substep) that replaces
the hand-tuned precession/wobble heuristic previously duplicated in `sim/simulate.py`
and `sim/battle.py`. This doc gates the engine **in complete isolation from Arc's game
logic** — no bowls, no tips, no friction model, synthetic inertia tensors only — before
`sim/battle.py`'s port (a separate, much larger initiative) builds on top of it.

Same spirit and format as `sim/score.py`: numbered criteria with concrete pass
thresholds, a self-test that must catch a deliberately-broken scorer, exit 0 iff all
criteria pass. `sim/score_rigidbody.py` implements this doc.

---

## Criteria (all must pass)

**1. Torque-free conservation.**
Zero external torque, arbitrary initial angular velocity, a genuinely asymmetric tensor
(exercising the general Euler's-equations case, not just the axisymmetric shortcut).
Run 20s at a 20,000 rpm-equivalent spin rate through the production `integrate_step`
path (spin-gated adaptive substep, not a hand-picked fixed step). PASS if rotational
kinetic energy and world-frame angular momentum magnitude both hold to relative drift
`< 1e-4` from start to end. (Empirically the real integrator drifts far below this —
~1e-8 at 5s under a *looser* substep bound than what ships in `params.py` — so this
threshold has wide margin, not a hand-tuned near-miss.)

**2. Fast-spin steady-precession limit — rate AND direction.**
Symmetric-tensor case (`I1=I2`), small lean, gravity-pivot torque only (no friction).
Measure the empirical precession rate of the spin axis and compare to the classical
limit `Ω_theory = m*g*r_com/(I_spin*ω_spin)` — the exact formula the *old* heuristic's
`orbit_omega` was hand-tuned to resemble without deriving. PASS if
`|Ω_measured| / |Ω_theory|` is within 5%, checked at two different spin rates (both
signs of spin, four cases total) to confirm convergence (the formula is a limit, not
exact at all speeds). This is the direct proof the new engine is a strict
generalization of the old model, not an unrelated one. Also asserts
`sign(Ω_measured) == sign(spin)` — a real top precesses in the SAME rotational sense
it spins; see this doc's changelog for why checking direction, not just rate, matters.

**3. Quaternion normalization holds.**
Over a long integration run (the same 20s/20,000-rpm scenario as criterion 1),
`|q|` never drifts from 1.0 by more than `1e-8` at any sampled step — RK4 does not
preserve unit-quaternion norm exactly, so this checks the renormalization step is
actually wired in, not just present in the source.

**4. Known torque-injection ramp.**
Constant torque about a single principal axis, zero initial angular velocity, a
genuinely asymmetric tensor. Because the gyroscopic coupling terms vanish identically
when the other two axes start and stay at zero, this has an exact closed form:
`ω1(t) = τ1·t/I1`, `ω2(t) = ω3(t) = 0` for all t. PASS if measured `ω1` matches the
closed form within `1e-6` relative error and `ω2`, `ω3` stay below `1e-9` absolute.

**5. Anti-gaming self-test (runs before criteria 1-4).**
A fabricated state sequence with angular momentum quietly growing every step under zero
applied torque must FAIL criterion 1's conservation check — mirrors `score.py`'s zombie
self-test: if the checker can't catch an obviously-wrong trajectory, it isn't gating
anything. `sys.exit(2)` (scorer corruption) if the fabricated sequence passes.

---

## Explicitly not covered here

Contact/friction torque, contact-point determination, gravity acting through a bowl
surface, spin-gated substep interaction with two-body contact gating — all of that is
Arc-specific physics that lives in `sim/battle.py`'s port (a separate initiative) and is
gated by `sim/score_solo.py`, `sim/score_stadium.py`, etc. This doc only certifies the
underlying math (Euler's equations + quaternion kinematics + RK4) is correct.

---

## Changelog — 2026-07-13: gravity-torque sign bug (found via playtest)

`sim/battle.py`'s `_rotational_torque` (the Arc-specific gravity-pivot torque this
doc's criterion 2 validates the general math for) had a genuine sign error: it computed
`tau = r_contact_body x Fg_body` (gravity force directly), but gravity itself
contributes ZERO torque about the COM (it acts there) — the real driver of precession
is the ground's NORMAL REACTION force at the offset contact point, `F_normal ~= -Fg`,
so the correct torque is `r_contact_body x F_normal = -(r_contact_body x Fg_body)`. The
missing negation made tops precess OPPOSITE their real gyroscopic sense from the moment
the Phase 1a port landed (2026-07-11) until this fix (2026-07-13, surfaced by a direct
owner playtest report: "the pre-launch ghost shows correct CW spin by default, but
battle needs 'reverse' toggled to get CW behavior" — traced to this, not a rendering
bug; ghost and real battle playback provably share identical rendering code).

Verified two independent ways before touching code: (1) an analytical derivation —
tilt a top toward -Y via `q0=(cos(θ/2),sin(θ/2),0,0)` (rotation by θ about world +X)
and hand-trace how the angular momentum vector `L` evolves under the (candidate) torque
— and (2) a numerical integration check using this doc's own criterion-2 machinery.
Both confirmed: with the old (missing-negation) formula, precession runs opposite the
spin's rotational sense; with the fix, precession runs SAME-sense, matching the
standard, well-established real-world gyroscope fact ("a spinning top precesses the
same rotational way it spins").

Criterion 2 was upgraded in the same fix to check `sign(Ω_measured) == sign(spin)` in
addition to the existing rate check — the ORIGINAL criterion 2 only ever compared
`abs(rate)` to theory, which is mathematically blind to sign: a negated torque produces
the identical |Ω| (same magnitude precession, just backwards), so the bug shipped
through the initial rigid-body-port review cycle undetected. The upgraded check would
have failed loudly against the original bug (verified: the pre-fix formula fails the
new sign assertion for both tested spin polarities).

This fix rewires the gravity-pivot torque's cross-product operand order (`Fg_body x
r_contact_body` instead of `r_contact_body x Fg_body` — cross-product antisymmetry,
`a x b = -(b x a)`, makes the swap and the negation equivalent, at zero extra runtime
cost in `battle.py`'s hot per-substep torque function) rather than literally negating
the result, for performance reasons specific to that hot path — this doc's own
`_crit2_precession_limit` test harness negates explicitly instead (`-np.cross(...)`),
since it isn't perf-critical and explicit negation reads more directly against the
derivation above.

Downstream consequences for Arc-specific behavior (lean now settles rather than grows
toward death, orbits settle toward an outer equilibrium rather than reliably spiraling
in) are Arc-specific and documented in `docs/stadium-acceptance-criteria.md`'s and
`docs/solo-mode-acceptance-criteria.md`'s changelogs, not here — this doc's own 5
criteria (synthetic tensors, no bowl/tips) were unaffected in shape, only criterion 2
gained the sign assertion described above.
