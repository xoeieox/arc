# Phase P acceptance criteria — pocket-park remediation + the return rail

**Gate:** `sim/score_pocket.py` (7 criteria + 2 severed-mechanism self-tests).
**Landed:** 2026-08-06. **Handoff:**
`docs/handoffs/2026-08-06-phase-p-pocket-park-and-rail.md` — read it for the
full measured diagnosis; this doc records what is gated and why.

## What this phase is

The roadmap's Phase P blocker: with the five staged flags on, needle and ball
traveled 0.1 m in 60 s (peak speed stuck at launch) and the flat bit's path
length jumped erratically with rpm — "close to a coin flip with respect to
spin". Measured mechanism (2026-08-06):

1. **The park state is a zero-slip rolling cone.** Contact slip collapses to
   2-3 mm/s while spin is still thousands of rpm; the lean azimuth whirls at
   a rate proportional to spin (fast torque-free coning, confirmed via its
   aliasing signature in the 50 Hz output); every Coulomb term is silent at
   rolling; the drive direction whirls with the cone and nets to zero.
2. **The floor-side traverse brake finished the job.** Charging translation
   at the tip-side coefficient (0.085 → 833 mm/s²) stopped any sub-driven
   body within ~0.5 s and erased every orbit (flower, ball coast, needle
   wander, outer-band orbit).
3. **In the reference stadium the park spot is the outer-band trough**
   (r ≈ 167.5, between the ridge and the boundary wall) — exactly where the
   real stadium's toothed rail lives.

## What landed

* **`C_ROLL_T`** (params.py, default −1.0 = legacy): splits the floor-side
  traverse coefficient from the tip-side one. Staged value 0.005 (ordinary
  hard-plastic rolling resistance). Mirrored in `tipcontact.py`
  (`tip_torque_force(..., c_roll_t=None)`).
* **The return rail** (roadmap 2c, unblocked by the 2026-08-06 patent/
  terminology research pass): a toothed guide band at the boundary wall
  meshing with the perimeter gear teeth every bit carries. Rack-and-pinion
  no-slip constraint `g = v_t + rho*w3`, relaxed by a capped tangential
  force with exact spin reaction `tau3 = F_t*rho` — dissipative by
  construction (`P = F_t*g <= 0`), converts spin into travel. Params
  `RAIL_R_MM` (0.0 = off, default), `RAIL_GEAR_R_MM`, `RAIL_K_MESH`,
  `RAIL_FMAX_G`, `RAIL_RAMP_MM`. Dead-beat capped per substep (never crosses
  `g = 0`), engagement ramped over `RAIL_RAMP_MM`.
* `battle.RAIL_SPIN_COUPLE` — self-test severing hook, `K_TIP_COUPLE`
  precedent. Never ship off-default.

## Criteria (measured bases in the gate's printed report)

| # | criterion | measured base | bound |
|---|---|---|---|
| 1 | no-op edges: `C_ROLL_T<0` ≡ `C_ROLL_T=C_ROLL` bit-identically; unreached rail bit-identical | exact | exact |
| 2 | mesh constraint closes in-band, both spin signs; direction = spin handedness; energy monotone non-increasing | rel err ~0.02 at 3000 rpm bench; worst E rise −0.4% | ≤ 8%; ≤ +0.5% |
| 3 | park-break: ball/flat @8000 park ≤5% of spin-alive frames with rail, ball ≥30% without; honest deaths 10–45 s | 0.0 / 0.0 / 0.834; sleep_out 22.4 s, topple 20.5 s | as stated |
| 4 | needle anchor + locality: rail on/off bit-identical; parks near centre; never beats launch speed; survives window | identical; r_tail 3.4 mm; vmax 446 | ≤30 mm; ≤1.1×launch |
| 5 | ordering: vmax needle < 0.25×ball; flat ≥1500; needle outlives; ball/flat die 10–45 s | 446 / 3650 / 3797 | as stated |
| 6 | rpm response (no-rail): flat path @8000 ≥ 3× @3000, honest deaths | 14.84 m / 1.62 m = 9.17× | ≥ 3× |
| 7 | umbrella: `score_tipcontact.py` | 12/12 | pass |

Self-tests: S1 `RAIL_SPIN_COUPLE=0` → criterion 2's energy check must fail
(unpaid dash = free energy). S2 rail at the launch radius → criterion 4's
locality must fail.

## Config the criteria pin

Reference stadium (roadmap §8.4) with **`WALL_RIM_SLOPE` 6.0 → 12.0**: 6.0
was the pre-rail containment knee; the rail's mesh speed at 8000 rpm
(`rho*w` = 4.19 m/s) needs the banked-turn ceiling `sqrt(12*g*r)` = 4.5 m/s.
Launch is a bowl-interior rip (r = 60 mm) — the older bench launch at r = 95
started practically on the ridge crest of a 105 mm bowl and confounded every
rail measurement with launch momentum.

## Known, documented limits — do NOT widen tolerances to hide them

* **The airborne-wall gap (Phase 4 prerequisite, measured and traced):**
  a fast body coming off the wall-band crest goes ballistic (z up to
  ~130 mm), and both the boundary check and the wall surface are
  height-agnostic/absent while airborne — the top flies OVER `R_OUT`. This
  is why: the rail is only anchored at 8000 rpm here (14k+ mesh speeds
  exceed any banked containment and eject ballistically; 3000 rpm ejects
  via the crest ski-jump), the quake-hop mechanism cannot be exercised in
  the reference stadium, and criterion 6 gates the no-rail configuration.
  Phase 4's first deliverable must be airborne-vs-wall interaction; every
  energetic mechanism is currently capped by this gap, not by its own
  physics.
* **The flower is still not drawn** (excursion ~1.0-1.2 in the healthy
  runs). The 2026-08-05 diagnosis survives: the wheel drive pumps the orbit
  monotonically; fixing the brake (this phase) was necessary but not
  sufficient. The remaining candidate mechanism is the rattle's
  drive-direction intermittency (Phase 4).
* **Whirl states are real physics, not a bug** (Euler-disk family — real
  coins/disks whirl for tens of seconds). What was wrong is that nothing
  could break them. The rail breaks them at the outer band; the centre-
  pocket whirl for needle/ball is correct stamina behaviour (owner: "ball
  and needle would be fine").

## Falsified while building this (kept out of the shipped model)

* **Locus-sweep traverse force** (charging the floor-side hysteresis on the
  contact-location velocity `v_com + d/dt r_c` instead of `v_com`): measured
  strictly worse (erratic mid-rpm ring-outs); at force-only it adds nothing
  the coefficient split doesn't.
* **Rayleigh cone-damping torques** (both floor-side `-c*N*n×(M^T u)` and a
  tip-side full-sweep generalization of `traverse_torque`): the generalized
  forces amplify transverse torque beyond what bounded contact traction can
  exert (facet Jacobian ~ `1/sin(rel lean)`), destabilizing low-rpm flat
  into instant ring-outs even when capped. Cone damping, if it is ever
  needed beyond the rail, must come from real vertical contact (Phase 4),
  not from hysteresis bookkeeping.
