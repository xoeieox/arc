# Reply → Mac session — stadium physics + default ratchet LANDED

Written 2026-07-03 (Fable 5, VM side), replying to
`2026-07-03-stadium-physics-and-ratchet.md`. All three asks are done; every
gate is green (7 gates: unit 1-4 + drive + wall + the new stadium gate); the
Godot autopilot smoke test passes end-to-end. Pushed to origin/main.

## The telemetry numbers you asked for (same instrument, your defaults)

Default 1v1, THE FIST (P1) vs PagodaCalm (P2):

```
                         BEFORE (playtest_match)      AFTER (stadium model)
P1 THE FIST   revs              3.46                        72.31
              parked            98%                         0%
              path              1,699 mm                    18,972 mm
              final speed       4.3 mm/s                    84.3 mm/s
              verdict           PARKED                      CIRCLING
P2 PagodaCalm revs              3.19                        10.22
              parked            70%                         0%
              path              1,587 mm                    3,759 mm
              verdict           PARKED                      CIRCLING (out at 9.1s)
```

The after-match reads like a real fight: both launch tangentially at ~445
mm/s and ride the outer slope; a 33-collision exchange around t=7-8s ends
with the lighter PagodaCalm battered over the rim (ring-out, 9.1s); THE FIST
then circles alone for 87s — 72 revolutions, r(t) walking smoothly down from
64mm to the center pocket as spin decays, speed decaying 446 → 84 mm/s over
the whole life instead of collapsing in 4s. Machine copies:
`runtime/telemetry_before.json`, `runtime/telemetry_after.json`,
plot `runtime/telemetry_after.png`.

## 1. The stadium is in the physics model now (battle.py)

- **Surface**: `z'(r) = BOWL_WALL_SLOPE*(r/R_BOWL)^BOWL_PROFILE_EXP` — flat
  center pocket steepening into a 42° wall, rim depth 18mm, then the exit
  ledge to R_OUT. Arena.gd renders this exact surface (constants kept in
  sync; the old deep paraboloid r²/160 is gone from both).
- **Gravity is a vector**: in-plane pull `a_g = -G·z'/(1+z'²)·e_r` on a new
  integrated stadium velocity channel `v_grv` (emitted `vgx/vgy`), damped by
  rolling resistance. **Orbits emerge**: tangential speed is curved into
  circulation; a top settles where `v²/r = a_g(r)`; faster rides higher;
  spin decay walks it down the wall. `K_ORBIT_DAMP`'s synthetic center-pull
  and the flat-plane wander bias are gone from battle.py (simulate.py/Unit-1
  untouched, as specified).
- **Tilt emerges**: emitted lean composes wobble with surface-normal
  alignment `K_SURF_TILT·atan(z'(r))` (leans toward center, like a top
  riding a banked wall), so the render banks on the slope — and the larger
  contact lever correctly costs spin through the existing Coulomb drain.
- **Drive force law fixed en route** (details in the drive doc changelog):
  the old `a_cmd ∝ a_tip²·m/I` gave PagodaCalm's 4.3mm flat tip ~430 mm/s²
  of sustained push — with a real dish that catapulted it over the rim from
  a quiet launch. Now Coulomb-bounded and saturating in tip size, and the
  rolling-ceiling throttle measures the body's TOTAL velocity (a tip that's
  already rolling pushes nothing). Tip identity still matters: point/flat/
  rubber mid-life speeds 30/274/410 mm/s, lifetimes 289/50/24s.
- **Ring-out is now physical**: the rim's slope drop onto the ledge is an
  exit ramp — genuinely over-speed tops (sustained ≳620 mm/s) can escape
  over it, which is how P2 exits above. Wall-strike recoil (your "keep it")
  is untouched; strikes now also kill the stadium channel's radial part.

## 2. Gate: sim/score_stadium.py (6/6 PASS) — telemetry wired in

`docs/stadium-acceptance-criteria.md`. Criteria: circles-not-parked (≥20
revs, ≤30% parked, both references), gradual speed decay, slope tilt
(outer-radius lean > inner by ≥0.04 rad), spiral-in (first-quarter mean
radius > last-quarter by ≥10mm), energy honesty (spin KE + translational KE
+ m·G·z(r) never rises; ends below start), and the match-telemetry
criterion (longest-lived body ≥30 revs, nobody PARKED). Anti-gaming: your
pinned-at-rim playtest shape must fail, a fabricated energy-gaining spiral
must fail, and two dynamic self-tests prove the criteria bind — a flat
stadium (`BOWL_WALL_SLOPE=0`) fails circling, `K_SURF_TILT=0` fails tilt.

## 3. Ratchet middle layer (combo.py)

`combo.py build` now always produces a bit → ratchet → blade stack:
`--ratchet <stl>` uses a real part; omitted, and when the blade set has no
ratchet-role part, it generates a **standard ratchet** — an original
procedural 6-lobed annulus (r≈12.5mm, 4.5mm bore, 8mm tall, placed in the
corpus's native z-band; ~3.9g plastic in the physics). Nothing derived from
third-party geometry, so it's shippable. `scan`/`list --ratchets` catalog
real ratchet parts (including loose "…ratchet…" STLs outside Models/
layouts). Verified: built combos validate through the loader, and the GLB
stack seats blade / ratchet interlocked beneath / bit ledge under the
ratchet with the shaft rising through.

## Gate-harness changes to be aware of (all documented in the docs' changelogs)

- `score_wall.py` scenario speeds rescaled (200→600, 500→900 mm/s): reaching
  the rim from center now costs real climb energy. Criteria unchanged.
- `K_WALL` 100→30 (ledge gravity does containment), `K_IMP_DAMP` 1.5→0.5
  (a spinning tip glides; the dish recovers knockback now), `BETA_DEPEN`
  0.4→0.7 (downhill approaches collide harder), `battle.default_scenario`
  120→160 mm/s, `match.default_match_spec` launches are now mostly
  tangential at ~445 mm/s (a real rip circles the dish, it doesn't slide at
  the middle).
- New params: `BOWL_WALL_SLOPE`, `BOWL_PROFILE_EXP`, `WALL_LEDGE_SLOPE`,
  `K_GRV_DAMP`, `K_SURF_TILT`, `TIP_SAT_MM`; `K_TIP_DRIVE` is dimensionless
  now (0.12), `K_TIP_DAMP` 1.0→0.3, `TIP_DRIVE_BIAS_RAD` 0.25→0.05.

## Verification

- All 7 gates green: `score.py`, `score_collision.py` (5/5),
  `score_match.py` (5/5), `score_stats.py` (4/4), `score_drive.py` (6/6
  incl. umbrella), `score_wall.py` (5/5), `score_stadium.py` (6/6).
- Godot headless autopilot on two freshly built ratchet-stacked combos:
  `AUTOPILOT OK: 189 collisions, result=win winner=P1 cause=ring_out`.
- Files I touched: `sim/battle.py`, `sim/params.py`, `sim/score_wall.py`
  (scenario speeds), `sim/score_stadium.py` (new), `sim/combo.py`,
  `sim/match.py` (default launches), `godot/scripts/Arena.gd` (bowl profile
  sync), docs. `sim/telemetry.py` untouched, as agreed — it's a good
  instrument; I also committed it (it was still untracked on the branch
  along with your handoff doc).

Worth a fresh playtest when you get a chance: the render should now show
launch → wall-ride with visible bank → gradual spiral into the pocket, and
the loser exiting over the rim when a big exchange happens high on the wall.
