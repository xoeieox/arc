# Quake Bit — Acceptance Criteria

Gate: `sim/score_quake.py` (exit 0 iff all 6 criteria pass). Like the other
phenomenological gates in this codebase, the three new constants below are
a starting proposal, not settled physics — the *shape* of each criterion is
the contract.

## The failure this exists to prevent

Direct playtest feedback on the tip-drive/airtime work: "the 'quake' bit is
specifically designed to induce jumping and erratic behavior (which I see
in the animation, but not in the physics)." The quake bit — a real
battling-top community bit type — had zero representation anywhere in the
codebase before this phase: no keyword classification, no distinct
mechanism, nothing.

## The model (sim/battle.py)

Unlike Phase 2's collision/wall vertical kicks (impulse-triggered, off a
real contact event), quake is **self-triggered**: a deterministic
pseudo-random per-frame check, computed ONCE per emitted frame (never per-
substep — a frame's substep count varies with spin/contact state, so a
per-substep check could fire the same event multiple times or skip it
entirely depending on how many substeps that frame happened to run):

```python
def _quake_phase(b, t):
    salt = stable_hash(b.id) / 104729.0   # NOT Python's builtin hash() —
                                            # that's process-salted for strings
    x = math.sin(b.rot * 37.13 + t * 61.7 + salt * 977.0) * 43758.5453
    return x - math.floor(x)               # deterministic [0,1)
```

A closed-form function of already-reproducible state (`b.rot`, frame time
`t`, a per-body stable-hash salt) — not a stateful RNG, so replay
determinism (this codebase's hard requirement) falls out for free. A
SECOND, independently-salted phase function (`_quake_direction`) picks the
lateral "stumble" direction, so it can't correlate with how close to
threshold the trigger check was.

When `_quake_phase(b, t) > 1 - K_QUAKE_RATE` fires (evaluated BEFORE that
frame's emission, so the kicked state is what actually gets recorded):

```
spin_frac = |spin| / spin_0
vz_hop     = K_QUAKE_HOP * spin_frac        # vertical kick, decays with spin
v_lateral  = 0.4 * vz_hop                   # smaller, correlated "stumble"
ke_injected = 0.5*mass*(vz_hop^2 + v_lateral^2)
dspin       = K_QUAKE_DRAIN * ke_injected / (I_spin * |spin|)
dspin       = min(dspin, QUAKE_DRAIN_CAP_FRAC * |spin|)   # per-event safety cap
```

`vz_hop`/`v_lateral` are added to `b.vz`/`b.vx_imp`/`b.vy_imp` and
`b.airborne` is set — reusing Phase 2's vertical-DOF substrate exactly (the
next substep's ballistic integration takes over from there, same as a
collision or wall-strike kick). `dspin` is paid from spin, exactly like the
drive channel's `alpha_tip` drain and the lobe-strike/bite mechanisms — a
hop is never free. A per-step `quake_event` marker and a per-body
`k_quake_drain` trajectory-metadata field (mirroring `alpha_tip_coeff`'s
role) are emitted so the mechanism is auditable from the trajectory alone.

**Scoping decision:** this phase does NOT modify `score_drive.py`'s
`crit3_energy_ledger` to "widen" its formula for quake, despite that being
the original plan. That check is deliberately narrow-scoped (drive-channel-
only KE — see its own docstring and the 2026-07-12 changelog in
`docs/drive-acceptance-criteria.md`), and stretching it to also cover
quake's vz/lateral channels risked breaking that documented, already-gated
scope. Criterion 4 below is a new, independently-scoped energy-honesty
check specific to quake instead, following the same shape without touching
the existing formula.

## Criteria

1. **Erratic heading** — a clear majority (>=30%) of quake events produce
   a measurable heading deflection (>=3°) at the event frame itself
   (before vs. after, the same pattern `score_wall.py`'s crit6 and
   `score_collision.py`'s crit6 already use for perturbation detection).
   *Dynamic self-test:* `K_QUAKE_RATE=0` (no events at all) must FAIL.
2. **Real hop** — `z > 0.1mm` the frame right after an event fires, not
   just lateral noise with no vertical component.
3. **Deterministic replay** — two identical runs produce byte-identical
   trajectories. *Dynamic self-test:* injecting a real `random.random()`
   into the trigger function must FAIL.
4. **Energy honesty** — doubling `K_QUAKE_DRAIN` roughly doubles the
   average QUAKE-SPECIFIC spin payment at event frames (isolated from
   ambient aerodynamic drag, which decays spin every frame regardless of
   quake — see landed numbers below for why this isolation step is
   required). *Dynamic self-test:* clamping the per-event drain cap
   (`QUAKE_DRAIN_CAP_FRAC`) to ~0, breaking the K_QUAKE_DRAIN-to-payment
   relationship, must FAIL.
5. **Rolling ceiling** — quake doesn't break the pre-existing drive-channel
   rolling ceiling (`|v_drv| <= |spin|*a_tip`); reuses
   `score_drive.py::crit4_rolling_ceiling` against a quake-tip body as a
   direct regression check.
6. **Umbrella no-regression** — `score_drive.py`, `score_solo.py`,
   `score_airtime.py` all still exit 0.

## Landed numbers (2026-07-13, K_QUAKE_RATE=0.03, K_QUAKE_HOP=220.0,
K_QUAKE_DRAIN=2.5, QUAKE_DRAIN_CAP_FRAC=0.05 — all uncalibrated starting
placeholders pending a human playtest pass)

- Canonical scenario (PagodaCalm, quake tip, 25mm/0mm launch, 8000rpm,
  20s): 40 quake events, mean heading deflection 11.5°, 57% of events
  exceed the 3° floor, real hop max_z=1.53mm.
- Criterion 4's ratio at 2x K_QUAKE_DRAIN: 1.48 (need within
  [1.2, 2.8] of the 2.0 target).

### Design bugs found and fixed while building this gate

- **Criterion 1's first two designs were both wrong.** Draft 1 (mean
  |heading change| over the whole run, quake-tip vs flat-tip) diluted to
  an 18% gap when >=50% was the bar — quake only fires ~3% of frames, so
  >95% of either run is ordinary orbit motion that looks similar on both
  tips. Draft 2 (variance of the heading-change sequence, windows near vs
  far from events) actually INVERTED — far-from-event periods measured
  MORE erratic, traced to genuine steady orbital heading rotation
  elsewhere in the run having nothing to do with quake (a smooth circular
  orbit has a large but roughly CONSTANT heading change per frame, which
  isn't "erratic" in any meaningful sense). Landed on a direct per-event
  before/after deflection measurement instead, which has neither problem.
- **Criterion 4's first design was circular.** It compared the observed
  spin payment against a formula that read its OWN gain
  (`K_QUAKE_DRAIN`/`k_quake_drain`) from the same trajectory's metadata —
  so disabling the gain (`K_QUAKE_DRAIN=0`) also zeroed the "expected"
  value together, making a genuinely broken drain path and an honestly-
  configured zero-cost hop indistinguishable. The dynamic self-test caught
  this immediately (it "passed" when it should have failed). Replaced with
  a proportionality check (double the gain, expect the payment to roughly
  double) and a self-test that clamps the per-event cap instead — a
  genuinely broken scenario the gain change can't route around.
- **Criterion 4 also needed to isolate ambient aerodynamic drag.**
  Aerodynamic drag decays spin every frame regardless of quake, and at
  typical battle spin it's roughly an order of magnitude LARGER than the
  quake-specific payment — the raw total spin drop at an event frame is
  almost entirely aero noise. Fixed by subtracting the analytically-known
  aero-only baseline for that exact frame (the same `w -= k*w*w*dt`
  formula `score_drive.py`'s `crit5_spin_cost` already uses), isolating
  the quake-specific contribution before comparing.
