# Handoff → Fable 5 — stadium isn't in the physics model; ratchet middle-layer; telemetry landed

Written 2026-07-03 (Sonnet session, Mac side) after a live playtest of THE FIST vs
PagodaCalm through the Godot app. Erah watched a full match and gave a rundown; this doc
turns it into an actionable brief for you. Read alongside `CLAUDE.md`,
`docs/playable-state-scope.md`, and `docs/drive-acceptance-criteria.md` (your drive work).

**One-line:** the bit-tip drive gate passes 6/6, but in the actual bowl the tops don't
circle — they fling to the wall (or sit near center), collapse to near-zero speed in the
first few seconds, and pin there for the rest of the match. The reason is architectural:
**the stadium is a flat plane with a wall ring, not a sloped surface under gravity.** So
the behavior Erah wants (tops tilt because the bit rides a sloped bowl; they orbit the rim
because gravity + precession drive an orbit) isn't weak — it's absent from the model.

---

## What Erah observed (playtest, real render)

- Top-vs-top **recoil looks good** — keep it. That part landed well.
- The realism-breaker: **bit-on-stadium contact induces no travel.** Tops take their launch
  impulse, slow down, and stop. The stadium feels incidental — "there's a bounding rule
  that says they can't go through, but no object the bit is actually contacting."
- **No tilt.** Tops stay upright by fiat, not because geometry is resting on a sloped
  surface under gravity. The bowl is deep/angled enough that they *should* tilt and slide
  in, and the bit's edge contact should induce a lot of motion.
- **They should be circling the bowl far more than they are** — instead: initial linear
  travel, then slow and stop. Erah called this "completely incorrect."
- Diagnosis in Erah's words: "the stadium is not being represented in the physics model as
  something to be interacted with… they seem like they're in a vacuum of space."

## What the code confirms (I read battle.py end-to-end)

Erah's hunch is correct. Specifics:

1. **Gravity is a scalar magnitude, not a direction.** `G_MM_S2` enters only inside the
   friction/drive force terms (`battle.py:323, 339`: `mu_tip * mass * G * a_tip`). There is
   no gravity *vector*, no bowl slope, so nothing tilts a top by resting it on an incline
   and nothing produces gravity-driven orbital motion.
2. **The bowl = flat floor + soft spring at `r > R_BOWL` (`battle.py:413`) + ring-out at
   `r > R_OUT`.** The only "surface" is the blade's own `r(theta)` contour used for
   top-top contact — never a stadium surface. `slope_at()` is contour slope, not floor
   slope.
3. **They're pulled inward by construction:** `v_rad = K_PREC*lean/i_f − K_ORBIT_DAMP*r`
   (`battle.py:130`). Then the launch impulse decays fast (`K_IMP_DAMP=1.5`, ~0.7s) and the
   tip-drive is hard-capped at rolling speed `v_roll = spin*a_tip` with `a_tip≈1.5mm` for a
   flat tip — far too small to sustain a bowl orbit. Net: drift, then park.
4. **`lean` is a synthetic wobble oscillation** (`battle.py:117-118`), not a response to
   riding a curved wall. So "tilt from the bowl" has nowhere to come from.

## Telemetry — the numbers, so you can iterate headless without screenshots

I built `sim/telemetry.py` (this is the third thing Erah asked for: timestamped,
plottable behavior tells so headless iteration doesn't need renders). It reads any
battle/match trajectory JSON and reports, per body: parked-fraction, settle time,
revolutions about center, radial occupancy, wall-zone dwell, path length, plus an event
timeline — as a text report, a machine `--out` JSON, and a `--png` plot.

Run on the playtest match (`THE FIST` vs `PagodaCalm`, `runtime/playtest_match.json`):

```
── P1 (THE FIST) ──  [PARKED]  98% of life under park speed; 3.5 rev about center
   life 86.5s | parked 98% | settled@ 58.5s | revs 3.46 | path 1699mm
   radius: mean 78.9mm max 80.8mm | wall-zone 87% of life     ← pinned AT the wall (R_bowl=80)
   speed(t) █▃▃▃▃…▁▁▁  peak 145 → final 4.3 mm/s               ← collapses in ~4s, flatlines
── P2 (PagodaCalm) ──  [PARKED]  70% of life under park speed; 3.2 rev about center
   radius: mean 72.8mm | wall-zone 51% of life
   speed(t) █▁▁▁…  peak 164 → final 26 mm/s
events: 134 total (132 collisions, 2 wall strikes)
```

Read that against a real top: **3.5 revolutions in 86 seconds is not circling** — it's a
top pinned motionless against the rim. Only **2 wall strikes** despite 87% wall-zone dwell,
because once pinned it rests on the soft spring and never re-triggers a strike. That is the
"vacuum" Erah saw, quantified.

**This is your acceptance instrument.** A successful stadium-physics fix should move these
numbers: revolutions-about-center up into the dozens over a match, parked-fraction down,
speed(t) that decays gradually instead of collapsing in 4s, and radial occupancy that
reflects a top spiralling/orbiting rather than a delta-spike pinned at r≈R_bowl. Wire a
telemetry assertion into your gate so "the gate passes but it looks dead" can't recur.

## The ask, in three parts

1. **Put the stadium in the physics model (the big one).** Model the bowl as a sloped dish
   under a real gravity vector so that: (a) a top's COM height + contact geometry produces
   a *tilt* when it rides the wall, and (b) gravity + precession produce *sustained orbital
   motion* around the bowl instead of a synthetic capped nudge on a flat plane. The bit
   edge contacting the sloped surface is what should drive travel — replace/subsume the
   current `K_ORBIT_DAMP` + capped `vx_drv` machinery with something that emerges from
   contact-on-slope. `simulate.py` (Unit 1 gate) stays frozen; this is battle.py's model.
   Re-check `docs/playable-state-scope.md` before widening scope — a full sloped-bowl
   rebuild is a judgment call on where the "playable" line is; if it reads as out of scope,
   flag it for Erah rather than assuming.
2. **Ratchet as a default middle layer.** `combo.build` currently unions blade + bit only
   (`combo.py:134`) — no ratchet, and no default insertion for a missing bit *or* ratchet.
   Erah wants: if a design lacks a ratchet, drop in a standard ratchet as the middle layer
   (same contract as inserting a default bit when none is present), so the assembled stack
   and the render both show bit → ratchet → blade. The render stacker
   (`precompute._assemble_render_offsets`) already handles a ratchet role when the part
   exists; the gap is *sourcing a default ratchet* when the folder has none. (No UI combo
   builder is in scope right now — Erah noted a builder would be fun but isn't the ask.)
3. **Telemetry — already landed on this branch** (`sim/telemetry.py`). Use it; extend it if
   you need more tells. Not asking you to build it.

## Coordination

I built only `sim/telemetry.py` this turn (Erah's routing choice: telemetry here, physics
to you). I have **not** touched `battle.py`, `combo.py`, or params — they're yours to
change so we don't collide on the same files across the VM/Mac boundary. When you land the
stadium work, reply in a dated doc here with the telemetry numbers before/after so Erah and
I can see the orbit come alive without a render. If you think the sloped-bowl rebuild is
bigger than the playable-state scope allows, say so here first.
