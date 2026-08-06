# Phase P — the pocket park diagnosed and broken; the return rail built

**Date:** 2026-08-06
**Gate:** `sim/score_pocket.py` — 7/7 PASS + 2 self-tests.
**Predecessors:** `docs/handoffs/2026-08-05-phase-2-stadium-as-geometry.md`
and the roadmap's §2 (Phase P). **Read `docs/physics-roadmap.md` first** —
it has been amended in place with everything here.

---

## 1. Headline

| roadmap claim (§2) | verdict |
|---|---|
| Framing 1 — the precessing drive's averaged force is second-order and integrated away by the substep structure | **Refuted as an integration artefact, confirmed as physics.** The whirl is real: a zero-slip rolling cone (Euler-disk family). Slip collapses to 2-3 mm/s at thousands of rpm; the lean azimuth circulates at a rate ∝ spin (measured via its aliasing signature); the drive whirls with it and genuinely nets zero. Nothing to fix in the integrator. |
| Framing 2 — the settled-lean equilibrium is wrong; the top shouldn't reach 20° in the pocket | **Refuted.** Only the flat sits at 20.9° (its rim-riding equilibrium, correct per owner testimony). Ball parks at 2.5°, needle at 1.0° — the park does not depend on the 20° lean. |
| Framing 3 — the pocket is genuinely a stable attractor and the rattle breaks it, in which case Phase 4 moves ahead | **Confirmed, with a twist.** The whirl states are genuinely stable under any bounded contact model. But the outer-band park (where ball/flat actually park in the reference stadium) is broken TODAY by the return rail — the real stadium's own mechanism in exactly that zone. The centre-pocket park (needle/ball) is correct stamina behaviour. What remains for the rattle/Phase 4 is the flower and the >8000 rpm rail regime. |
| — (found, not predicted) | **The floor-side traverse brake was the second half of the disease**: charging translation at the tip-side 0.085 = an 833 mm/s² Coulomb brake that killed every orbit in ~0.5 s. Split off as `C_ROLL_T` (staged 0.005). |

## 2. The measured mechanism, in three traces

1. **Whirl:** in the parked state the 2 s-windowed lean-azimuth rate sweeps
   smoothly through the ±157 rad/s aliasing bands as spin decays — the
   signature of a true circulation rate of hundreds of rad/s, proportional
   to spin. That is fast torque-free coning, not the ~0.5 rad/s gravity
   precession.
2. **Zero slip:** `_contact_torque_force` probes show slip collapsing
   1565 → 1.8 mm/s (ball) and 3882 → 3.2 mm/s (flat) while spin is still
   3000-5700 rpm; instantaneous friction |F| collapses with it; the
   vector-averaged net force is ~0-8 mm/s². Coulomb is silent; the cone is
   kinematically rolling; nothing damps it.
3. **Excitation:** the cone is pumped by terrain transitions (the trough
   crossing, wall strikes). During the flat's healthy running phase the
   azimuth rate is a *coherent* −0.5 rad/s and it drives fine; capture
   happens when a transition excites the cone at low speed.

## 3. What landed

* **`C_ROLL_T`** — floor-side traverse coefficient split (battle.py +
  tipcontact.py mirror, legacy-exact at the default). With it at 0.005:
  needle wanders then anchors the centre (0.21 → 2.6 m), flat runs the
  stadium 14-17 m at 8-20k rpm with owner-band lives, and the rpm response
  becomes monotone-then-plateau instead of a coin flip.
* **The return rail** (roadmap 2c, unblocked by the same-day patent research
  pass in `arc_designer/docs`): rack-and-pinion mesh constraint
  `g = v_t + rho*w3`, capped relaxation force + exact spin reaction,
  dissipative by construction, engagement band at the boundary wall.
  Measured at 8000 rpm in the reference stadium (WALL_RIM 12): ball goes
  from parked-with-spin (83% of spin-alive frames) to a 27 m rail ride dying
  sleep_out at 22.4 s with ZERO parked frames; flat 19 m, topple at 20.5 s,
  zero parked frames; needle bit-identical (never reaches the band).
* Gate + acceptance doc; roadmap amended in place.

## 4. Falsified this session — recorded so they are not re-derived

1. **Locus-sweep traverse force** (`v_com + d/dt r_c` instead of `v_com`,
   force-only): strictly worse (erratic mid-rpm ring-outs); adds nothing
   over the coefficient split. The isolation matrix is in the gate-adjacent
   scratch benches; headline: mode-0 (plain `v_com`, split coefficient) beat
   both sweep variants on every symptom.
2. **Rayleigh cone-damping torques** (floor-side `−c·N·n×(Mᵀu)`; tip-side
   full-sweep `traverse_torque` generalization): the generalized force
   amplifies transverse torque by the contact Jacobian (`~1/sin(rel lean)`,
   unbounded near upright) beyond what bounded contact traction can exert —
   destabilizes low-rpm flat into instant ring-outs even Jacobian-capped.
   Hysteresis bookkeeping cannot be the cone damper. (It also shouldn't be:
   real Euler-disk whirls persist for tens of seconds.)
3. **Quake hops as a whirl-breaker cannot be tested yet** — see §5.

## 5. THE BLOCKING GAP FOUND: airborne bodies ignore the wall

Traced frame-by-frame (flat@3000, rail on): the top surges up the wall band,
comes off the crest inward, the surface drops away beneath it, `z` jumps to
+130 mm — ballistic — and it crosses `R_OUT` in mid-air, where
`is_out_of_bounds` is height-agnostic and the wall surface does not exist.
Ring-out at 1.0 s. The same gap:

* ejects every rail dash above ~8000 rpm (mesh speed exceeds banked
  containment, exit is ballistic over the wall);
* made the quake-hop/rattle experiment impossible in the reference stadium
  (every hop near the band flies out);
* will cap ANY energetic mechanism (vkicks, collisions near the wall) at
  the same ceiling.

**Phase 4's first deliverable is therefore airborne-vs-wall interaction**
(a ballistic body inside `R_OUT` whose arc intersects the wall band should
strike it; ring-out should require actually clearing the wall's height), and
after that the rattle. The roadmap's §5.1 priority note is superseded: Phase
4 is no longer optional polish behind Phase 3 — the rail's full rpm range,
the quake bit's stadium behaviour, and the flower all queue behind it.

## 6. What this does NOT fix (so the next session doesn't rediscover)

* **The flower.** Excursion still ~1.0-1.2 in healthy runs. The 2026-08-05
  diagnosis survives intact: the wheel drive pumps the orbit monotonically;
  the brake fix was necessary, not sufficient. Candidate: rattle
  intermittency (Phase 4).
* **The >8000 rpm rail regime** — blocked on §5, not on the mesh model.
* **`WALL_RIM_SLOPE` 12 vs the §8.4 candidate's 6** — the gate raised it
  (banked containment for the 8000 rpm mesh speed); §8.4 should be updated
  when the sizing is adopted, and the real answer may be Phase 4's wall
  collision rather than steeper banking.
* **Tuning-panel exposure** of `C_ROLL_T`/`RAIL_*` — deliberately not added
  this session (the tuning catalog is curated and separately gated); a
  cheap follow-up.

## 7. Reproducing

`.venv/bin/python sim/score_pocket.py` (~4 min; `--skip-umbrella` to skip
the tipcontact re-run). Every bench in §2 is a `battle.simulate_battle` call
on a single-body spec — the gate file's `ref_run`/`_mesh_run` are the
canonical configs. `sh sim/run_gates.sh` for the full suite.
