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
