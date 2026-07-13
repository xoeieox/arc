# Unit 2 — Two-Body Collision: Acceptance Criteria

Unit 1 shipped with a headless, objective, anti-gameable gate (`sim/score.py`, 5 criteria
+ a zombie self-test) — that gate is *why* the agentic loop worked: it never needed a
human to look at output and judge "does this feel right." `docs/collider-design-brief.md`
§6 scopes the two-body collision work but explicitly leaves it without an equivalent gate
("open, unsolved problem"). This doc fills that gap, in the same spirit and format as
`score.py`, so Unit 2 has the same kind of objective stopping condition.

These criteria are a starting proposal, not settled physics — tune thresholds against
real runs the same way Unit 1's were tuned, but do not remove or weaken a criterion to
make a broken model pass it (that's exactly what the zombie test below exists to catch).

A `sim/score_collision.py` implementing this (mirroring `sim/score.py`'s report format:
`[PASS]`/`[FAIL]` lines, exit 0 iff all criteria pass) is Unit 2 deliverable work, not
pre-built here — the physics engine and its collision resolution don't exist yet.

---

## Input: a two-body collision trajectory

Extends the Unit 1 trajectory schema per §5's schema-evolution notes: every step carries
a `body_id`, and trajectories are segments seeded from a snapshot state rather than
always starting at rest. A collision test trajectory covers one arena with exactly two
bodies from just before first contact through some fixed window after (e.g. 5s).

---

## Criteria (all must pass)

**1. Momentum sanity — no energy created by contact.**
Project each body's velocity onto the contact-normal axis at the moment of impact. Sum
`mass_i * v_normal_i` immediately before and immediately after. PASS if
`|momentum_after| <= |momentum_before| * 1.05` (5% slack for numerical integration error,
not a restitution excuse). This is the single most important check — anything that fails
it is not physics, it's a special effect.

**2. Spin-steal is one-directional and bounded.**
Compare `|spin|` for both bodies before and after contact. PASS if:
 - the slower-spinning body's `|spin|` does not decrease, and
 - the faster-spinning body's `|spin|` does not increase, and
 - the transferred amount does not exceed the donor's own pre-contact angular momentum
   (`I_spin * spin`).
A model where both bodies speed up, or where the slow body loses spin to the fast one, is
not spin-steal — it's a scorer that would falsely pass a broken implementation.

**3. No sustained interpenetration.**
Using the `r_env` contours (§2 of the design brief) of both bodies, compute the surface
separation each step for 1s after first contact. PASS if separation never stays negative
(bodies overlapping) for more than 2 consecutive steps — a single-step overlap during
resolution is fine, a body sitting embedded in another is not.

**4. Contact shape actually matters (contour sensitivity).**
Run the identical scenario twice: once with both bodies' real `r_env` contours, once with
both replaced by a circle at their mean radius (same mass/I_spin, contour swapped only).
PASS if the resulting post-collision orbit radius or knockback distance differs by more
than 15% between the two runs. This is the collision-specific version of Unit 1's zombie
test: if contour swap doesn't change the outcome, the "contour-based contact" requirement
in design-brief §6 has silently degraded to circle-vs-circle and the model is lying about
what it's doing.

**5. Mass/inertia asymmetry produces asymmetric outcome.**
Symmetric head-on collision between a light top (Reference A stats) and a heavy top
(Reference B stats — see the fixture gap noted in `collider-design-brief.md` §2, closeable
now from `Community Designs/Leftburst/THE FIST/`; `Calibration Data/SwitchPro/Basic
Collision.csv` also has a worked real elastic-collision example usable as a second
cross-check). PASS if the lighter body's
post-collision speed change exceeds the heavier body's by at least 25% (heavier bodies
resist knockback more) — same shape as Unit 1's criterion 4/5, applied to collision.

**6. COM-height battle-liability (added 2026-07-11, rigid-body port Phase 1b).**
A taller/heavier COM is more gyroscopically stable in SOLO mode (no perturbation to
destabilize it — see `docs/solo-mode-acceptance-criteria.md`'s explicit exclusion of a
COM-height-topple criterion for exactly this reason), but the same height becomes a
liability once a collision knocks the top off its spin axis. Controlled same-body test
(only `com_height_ratio` scaled 1x vs 2x, mass/inertia/contour held fixed — isolates the
one variable, same pattern as the old `score.py`'s sub-sim criteria): PASS if the 2x-COM
body picks up >=10% more lean in the 0.3s after an identical head-on hit than the 1x
baseline, AND re-running the 2x case with the new transverse-torque mechanism's
off-switch (`K_COLLISION_LEVER_FRAC=0`) shows >=20% less perturbation than with it on —
proving the effect traces to the new contact-point torque, not an unrelated confound.

---

## Anti-gaming self-test (run first, before scoring anything real)

Construct two fake degenerate scenarios by hand and assert the scorer rejects them —
same pattern as Unit 1's zombie test, adapted to two bodies:

- **Teleport case:** two bodies that start already overlapping at t=0 with zero relative
  velocity, "colliding" with no approach. Assert criterion 3 fails it (this is not a
  legitimate contact event, and a scorer that can't tell the difference between "a real
  approach-and-hit" and "two bodies spawned on top of each other" isn't measuring
  anything).
- **Free-energy case:** a fabricated post-collision state where both bodies' combined
  kinetic energy exceeds the pre-collision total by a wide margin (e.g. 2x). Assert
  criterion 1 fails it. If the scorer would pass this, the scorer itself is broken —
  abort loudly (mirror `score.py`'s `SCORER ERROR` pattern), don't silently continue.

---

## What this does not cover

Sequential-launch match structure (design-brief §7) and the derived-stats display (§8)
are separate, later units and need their own criteria once Unit 2 is real — don't
retrofit those concerns into this gate.

---

## Changelog — 2026-07-06: gear-tooth strike (spin/shape feed the knockback)

Recoil felt too uniform: a lobed, high-RPM "attacker" top hit no harder than a smooth,
slow one at the same closing speed, because spin only ever fed the tangential
friction/spin-steal terms — never the outward impulse itself. `sim/battle.py`'s
`_resolve_contact` now adds a rotational term to the closing velocity used for the
restitution impulse: each body's own contour slope at the contact bearing, times its
spin, capped at that body's physical rim speed `|spin*r|` (so a noisy mesh derivative
can't fake an unphysical hit). A circle has zero slope everywhere, so a smooth top gets
nothing extra regardless of RPM — this is exactly the "attacker shape + high RPM should
land harder" behavior, sourced from real geometry, not authored. The bonus is paid from
the faster-spinning body's own spin (never the slower/receiving body — its gear-mesh
spin-steal margin is too thin to also tax), capped like the existing wall-strike scrub.

New params (`sim/params.py`): `K_LOBE_SPIN=0.015` (ceiling is ~0.02 before crit1's
restitution-growth bound starts failing on the default scenario; landed with margin),
`K_LOBE_SPIN_DRAIN=0.5`, `LOBE_SPIN_DRAIN_CAP=0.03`.

Verified with a rotational-phase sweep (24 phases, PagodaCalm vs THE FIST, matched
launch speed): before, knockback speed-change was a tight 297-338 mm/s band with 2/24
ring-outs; after, 88-630 mm/s with 7/24 ring-outs (up to 12/24 when one top also has a
real RPM edge) — hit outcomes are now genuinely phase- and RPM-dependent, not just a
function of closing speed. All 5 criteria + both self-tests still pass.

---

## Changelog — 2026-07-06: contact-envelope band-limit + contact-gated substep
## refinement (the 0-20,000 rpm pass)

Two changes landed together; both trace to
`docs/handoffs/2026-07-06-contact-envelope-noise-and-rpm-ceiling.md`.

**1. Band-limited contour extraction (`sim/analyze.py`, `R_ENV_HARMONICS_MAX=24`).**
The raw per-degree max collapsed all Z-heights with zero smoothing, so internal CAD
ribbing manufactured phantom teeth (Reference B read 18 lobes for 4 real scroll wings;
one corpus attacker read 41+), inflating slope content and making high-RPM collision
outcomes a resolution artifact. Full rationale and treatment selection in CLAUDE.md's
Tier-0 changelog. Against the corrected contours alone (still at the old fixed 4ms
substep), all 5 criteria passed with no constant changes ("contour matters": 57% vs
the 15% floor).

**2. Contact-gated substep refinement (`sim/battle.py` + `sim/params.py`).** Frames
where two live bodies could touch now run at a spin-resolving substep
(`CONTACT_ROT_MAX_DEG=1.0`, ceiling `N_SUB_CONTACT_MAX=2400`); all other frames —
including every single-body sim, so the live launch preview's latency budget is
untouched — keep the coarse `DT_SUB` base. Gating is purely state-dependent, so replay
determinism is preserved. Measured (episode-summed first-encounter impulse, 32
golden-angle phase pairs, Tier-0 pair): the shipped 1-degree cap matches a 2x-refined
reference within 0.6% at 3k/10k/20k rpm with CV 0.03-0.15, vs a -24%-biased mean at
the old 72 deg/substep and pure aliasing noise above ~4k rpm. Cost: a 20s default
battle runs 13.9x realtime at 3k rpm, 5.5x at 20k.

Refinement changed what the gate's scenario actually resolves, so two mechanisms were
honestly refit rather than just re-run (the expected outcome per the handoff):

- `K_LOBE_SPIN` 0.015 -> 0.004, `K_LOBE_REST` 3.0 -> 1.0. Grazing-touch contact
  detection strikes tooth *faces* systematically (the old coarse sampling hit them
  only by luck), so the same gains ran hotter and blew crit1's restitution bound
  (v_rel_n 288 -> 457 mm/s). The refit re-lands crit1 with 11% headroom while keeping
  crit4's contour differentiation at 31%.
- Spin-steal is now impulse-proportional (`K_STEAL_LEVER_MM=0.2` replaces the
  time-rate `K_STEAL=0.6`/s): refinement resolves encounters at their real sub-ms
  duration, so a per-second-of-overlap rate — implicitly calibrated to the artificially
  long penetrations of 4ms substeps — integrated to ~zero and failed crit2. Angular
  impulse = lever x normal impulse J is resolution-independent (torque and normal
  force integrate over the same contact window); directional/budget semantics are
  unchanged.

All 5 criteria + self-tests pass at the final configuration, as do the other 7 gates.

## Changelog — 2026-07-11: rigid-body port Phase 1b (contact-point torque)

`_resolve_contact`'s existing normal (`J`) + tangential (`Jt`) impulse — unchanged, still
applied to `vx_imp`/`vy_imp` exactly as before — now ALSO produces a transverse (off-axis)
angular impulse: `dL = r_lever x J_vec` at each body's own 3D lever arm from COM to the
contact point (horizontal: the existing contact radius; vertical: `+h_tip` above COM,
`K_COLLISION_LEVER_FRAC` in `params.py`, same `h_tip = com_hr * r_max` scale already used
and gated for solo-mode ground-contact torque), `dOmega = I^-1 . dL` in the body's own
principal frame. This is what lets a hit knock a top's spin axis off-kilter (lean/nutation)
— previously impossible, since collision only ever touched planar velocity and scalar
Z-spin. Only the transverse (X,Y body-frame) components are applied; the Z-axis component
of `r x J_vec` is deliberately dropped to avoid double-counting against the existing
gear-mesh spin-steal/lobe-drain mechanisms, which already move angular momentum along the
spin axis via their own gated, budget-based formula — this addition touches a degree of
freedom (transverse omega) nothing else in `_resolve_contact` reads or writes.

The exact vertical-lever-arm convention (`+h_tip`, mirroring the ground tip's `-h_tip` on
the opposite side of COM) is a first-pass calibration choice, not a measured constant —
the sim has no real 3D contact-height data (`r_env`'s contour is a top-down, Z-collapsed
projection by design; see CLAUDE.md's Tier-0 changelog). `K_COLLISION_LEVER_FRAC` (default
1.0) is the tunable dial if this needs adjusting once played.

Direct measurement confirmed the mechanism works in the intended direction (owner's stated
hypothesis: solo mode rewards a tall/heavy COM with genuine stability, but battle punishes
it once knocked off-axis) — but ONLY in a controlled, single-variable test. A raw
cross-reference check (real PagodaCalm vs THE FIST) showed the OPPOSITE direction at
first, because THE FIST's much larger absolute mass/inertia (a confound: bigger/heavier
designs resist ANY perturbation more, independent of COM ratio) outweighs its higher COM
ratio. This is real, physically honest behavior, not a bug — it's why criterion 6 isolates
`com_height_ratio` alone (mass/inertia/contour held fixed) rather than comparing the two
Tier-0 references directly. Caveat: this isolates the PROPS-DICT FIELD, not a fully
physically-independent DOF — a real body with 2x the COM height would also carry a
different (larger) transverse inertia tensor that resists the new torque more, which the
synthetic scaling doesn't touch, likely inflating the measured margins vs. a truly
self-consistent redesign. The qualitative direction is the load-bearing claim; margins are
set with room to spare for that inflation.

All 6 criteria + self-tests pass at the final configuration, as do the other 12 gates
(`score_rigidbody.py`, `score_solo.py`, `score_wall.py`, `score_drive.py`,
`score_stadium.py`, `score_box_stadium.py`, `score_match.py`, `score_builder.py`,
`score_stats.py`, `score_card.py`, `score_tuning.py`, and the frozen `score.py`).
