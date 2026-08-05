# Slope-relative contact frame — implemented, measured, shipped OFF

**Date:** 2026-08-05
**Predecessor:** `docs/handoffs/2026-08-05-phase-a-landed-and-next-steps.md`
(read that first — its §0 mandate, §2 corrected diagnosis and §3 owner testimony
all still hold and are not repeated here).
**Status:** step 2 built and gated behind `SLOPE_CONTACT_FRAME = 0`; step 3 ported
in full and default-off; steps 4-5 **not started** — see §5 for why, and for the
one decision that unblocks them.

---

## 1. What landed (all 17 gates green, flag off = bit-identical to `76d272f`)

| Change | File | Default |
|---|---|---|
| `surface_normal(x, y, params)` + slope-relative contact solve | `battle.py` | `SLOPE_CONTACT_FRAME = 0` (off) |
| `traverse_torque` scalar port | `battle.py` | `C_ROLL = 0.0` (off) |
| `traverse_force` — the translational half, NEW | `tipcontact.py` + `battle.py` port | `C_ROLL = 0.0` (off) |
| compliant-rim `d_rim` patch branch, scalar port | `battle.py` | `D_RIM_MM = 0.0` (off) |
| `C_ROLL` / `D_RIM_MM` on the tuning surface | `tuning.py` | 47 dials (was 45) |
| crit8 parity extended to all four `(c_roll, d_rim)` corners | `score_tipcontact.py` | — |
| crit12 — traverse resistance, translational half | `score_tipcontact.py` | 12/12 PASS |
| self-test S6 — severed translational traverse | `score_tipcontact.py` | — |

With every flag at its default the whole engine is **byte-identical to HEAD**
(verified by trajectory hash on four scenarios: bowl/box × solo/two-body).

### The one genuinely new mechanism: `traverse_force`

Phase A landed `traverse_torque` — hysteresis charged for the contact sweeping
around the tip's own contact circle, at rate `|w3|*a_c`. The contact **also**
sweeps across the FLOOR whenever the body translates, at rate `|v_com|`, and the
same loading/unloading cycle costs the same energy per unit of contact travel.
Charging only the rotational half is not a conservative simplification; it leaves
the Coulomb force at a rim contact as a wheel drive with **nothing at all**
opposing it. So:

```
F_roll = -c_roll * N * v_com / sqrt(|v_com|^2 + V_ROLL_REG^2)
```

One coefficient, two channels, no second dial. Gated by crit12 against the
closed-form coast-down (`decel = c_roll*g`, measured 833.5 vs 833.6 mm/s²) plus a
boundedness check and a both-halves dissipation ledger.

The balance it produces is a real consistency win. Setting drive equal to
resistance,

```
mu*N*s/sqrt(s^2 + (a_eff*w)^2) = c_roll*N   =>   v = a_c*w*(1 - k/sqrt(1-k^2)),  k = c_roll/mu
```

At `c_roll = 0.085` (the value Phase A measured from **spin life**, against the
owner's ~77 s target) and `mu = 0.135`, `k = 0.63` gives `v = 0.22*a_c*w` = **800
mm/s at 8000 rpm** — which is the observed real-world travel scale for a wide
flat bit. Two independent observables, one coefficient. Measured travel with the
frame on: `vmax` 790-840 mm/s, against 963 mm/s with the translational half
missing.

---

## 2. What the slope-relative frame actually does

`battle.py` solved tip contact against the **world vertical** — the long-flagged
"flat-Earth contact approximation". `surface_normal` replaces that with the local
dish normal; on a flat floor it returns exactly `(0,0,1)` and every branch
collapses to the previous arithmetic expression-for-expression, so the box
stadium and `score_tipcontact`'s origin-probed parity criterion are untouched.

Turned on, it does exactly what the predecessor doc predicted:

- An upright top on the dish slope reads as leaning by the **slope angle**
  relative to its own contact plane, so the exact facet+cap solve puts contact on
  the facet **rim** — the owner's "an upright top on a slope contacts the EDGE of
  its circle, and that edge drives it around the stadium like a wheel."
- The 2026-08-04 "settles and coasts" pathology is **gone** out on the dish: slip
  no longer collapses, and the rim lever gives a healthy Coulomb spin drain
  (`a_c*mu*N/I` = **-156 rpm/s**, i.e. ~51 s from 8000 rpm before traverse
  resistance is added at all).
- In a large-enough arena the resulting trajectory is the one the stadium gate
  wants: the canonical rip launch rides out, then spirals in from r=133 mm to
  r=16 mm over 26 s with speed decaying 686 -> 250 mm/s.

---

## 3. Why it ships OFF: the rolling ceiling exceeds the stadium

Rim contact makes the tip a **wheel of radius `a_c`**. Slip is zero — and the
drive therefore stops — only at

```
v_ceiling = a_c * omega
```

For PagodaCalm's measured facet (`tip_r_flat_mm` = 4.343) that is **3639 mm/s at
8000 rpm**. The bowl can hold at most

```
v_max = sqrt(g * sin(th)cos(th) * r) = sqrt(3923 * 160) = 792 mm/s   (r = R_BOWL, BOWL_WALL_SLOPE = 0.5)
```

and `sin*cos <= 0.5` caps that for **any** slope, so no dish profile fixes it.
Traverse resistance bounds travel at `0.22*a_c*omega` = 800 mm/s at 8000 rpm —
right at the limit — but the bound still scales **linearly with rpm**, and the
game runs 3000-20000 rpm.

Measured, canonical rip launch (`x=90, y=-30, v=446 mm/s`), `C_ROLL=0.085`,
`D_RIM_MM=0.05`, `K_DRAG_RESID=7.0736e-05`:

| scenario | outcome | vmax | path |
|---|---|---|---|
| PagodaCalm 3000 rpm | ring_out @ 2.3 s | 840 | 1456 mm |
| PagodaCalm 8000 rpm | ring_out @ 1.8 s | 790 | 1110 mm |
| THE FIST 8000 rpm | ring_out @ 1.9 s | 794 | 1140 mm |
| PagodaCalm 8000 rpm, launched at r=40 | sleep_out @ 40.3 s | 85 | 88 mm (parked) |

Without traverse resistance the same launches ring out at **0.8 s**. So the
mechanism helps materially and is still not enough.

Two further measured facts that constrain the fix:

- **`K_WALL = 30` mm/s² per mm was matched to the old speed scale.** It can hold
  a ~250 mm/s orbit; holding 900 mm/s at r=165 needs ~500. Raising it to 500 gets
  the 3000 rpm launch to survive 64 s with an 11.8 m path — but 8000 rpm still
  leaves.
- **`WALL_LEDGE_SLOPE = 0.0`** means everything past `R_BOWL` is a flat strip with
  zero restoring gravity and a hard cliff at `R_OUT`. A top that overshoots the
  rim travels in a straight line and is gone. With `WALL_LEDGE_SLOPE=1.5` **and**
  `K_WALL=500`, THE FIST at 8000 rpm survives **66.9 s riding the rim at r=161
  with a 47.7 m path** — visually exactly the wanted behaviour — while PagodaCalm
  at 8000 rpm still rings out at 2.7 s.
- **Turning the drive off via friction does not work.** At `MU_TIP_SCALE = 0.5`,
  `k = c_roll/mu > 1` and the balance equation has no solution: resistance always
  wins, there is no drive at all, and tops park in the pocket again (40 s life,
  29 mm of travel). The drive/no-drive transition is sharp in `mu`.

The bimodality is the tell: **near the centre the top leans over ~20.7° and parks
(the lean azimuth precesses, so the drive averages to nothing); out on the dish it
is held upright by the gyroscope and drives without limit.** The settled pocket
lean matches the predecessor doc's `0.57*atan(r_flat/com_h)` = 21.3° exactly, so
both regimes trace back to the same input.

---

## 4. Falsified while chasing this — do not re-derive

1. **Contensou cannot produce the rpm-dependent burnout here.** At rim contact the
   translational slip is *itself* `~a_c*omega`, so the lubrication factor
   `s/sqrt(s^2+(a_eff*w)^2)` reduces to `a_c/sqrt(a_c^2+a_eff^2)` — a constant,
   independent of rpm. Compliant rim + Contensou changes the drive by ~3% at
   `d_rim=0.05`, `A_PATCH_MAX_MM=1.0`.
2. **A compliant contact OFFSET does not rescue it either.** Modelling the load
   centroid over a Winkler contact gives `e = a - (3/7)*c_w` for a crescent of
   width `c_w = d_rim/sin(theta)`, falling to `a/4` only at full-diameter contact.
   Getting `e` meaningfully below `r_flat` at a 2.5° tilt needs `d_rim ~ 0.38 mm`.
   A hard plastic tip on a hard floor under 0.44 N indents on the order of
   **10 nm** — compliance is negligible and the rigid rim is the right model.
3. **Raising `WALL_CLIMB_MM_S` changes nothing.** The wall strike does fire
   (measured `v_r` 120 and 28 mm/s, both already under the 300 threshold); the top
   leaves because past `R_BOWL` there is no restoring force at all, not because
   the strike was skipped.

---

## 5. The decision that unblocks steps 4-5

Steps 4 (re-anchor gates) and 5 (re-derive `K_LOBE_SPIN`) both need the frame ON —
re-anchoring against a model that rings every launch out would bake the pathology
into the gates, and refitting recoil against it would repeat exactly the mistake
the predecessor doc warns about ("its input is currently collapsed, so any fit
made now is fitted to the bug"). So they are deliberately **not** started.

**The tip-geometry audit the predecessor doc §6 asked for is DONE — and it does
not rescue this.** Measured directly off PagodaCalm's real bit mesh
(`.../PagodaCalm/Models/Bit/metalflat_plastic.stl`, 59711 verts), radius vs
height above the lowest point:

| h (mm) | 0.02 | 0.05 | 0.10 | 0.20 | 0.35 | 0.50 | 1.00 | 1.50 | 2.00+ |
|---|---|---|---|---|---|---|---|---|---|
| r_max (mm) | 3.99 | 4.04 | 4.08 | 4.19 | **4.34** | 4.49 | 4.99 | 5.47 | 5.50 |

So the bit is a **genuinely flat disc of radius ≈4.0 mm** (it rises only 0.02 mm
out to rho = 3.99) with an edge fillet of radius ≈1.5-2 mm flaring to a 5.5 mm
maximum. Conclusions:

- `tip_r_flat_mm = 4.343` **overreads the true flat by only ~9%** — it is
  essentially right, and it is not near its 4.5 clamp by accident. The 4.3 mm
  lever, and therefore the rolling ceiling, is real geometry.
- `tip_r_curv_mm = 8.563` **is confirmed meaningless as a contact curvature**:
  the true near-tip curvature is ~400 mm (flat) and the edge fillet is ~1.75 mm.
  The 2 mm sagitta band averages the flat, the fillet and the flare together.
  Fixing it would not help here, though — with a correct fillet radius,
  `r_flat > r_curv`, `alpha_f` clamps to 90°, and the contact is the facet rim at
  *every* lean, which is what already happens below 30.5°. A filleted edge also
  puts the contact at `a + rho_f*sin(theta)`, i.e. slightly *further* out, never
  nearer the axis.

That removes the cheapest option. The remaining two:

1. **Give the spin axis a route to align with the local surface normal.**
   `K_SURF_TILT` already *asserts* that a top's lean tracks 0.95× the local
   surface tilt, but only inside `contact_tilt_factor` — the rigid-body dynamics
   never makes it true. Measured, the axis does drift toward the surface (world
   lean 2.3° -> 5.6° over 2 s) but ~10x too slowly to matter before the top
   escapes. A top aligned with the surface contacts flush and is not driven at
   all, which closes the loop. This is genuinely new physics and needs its own
   gate.
2. **Re-anchor the stadium's outer wall** (`K_WALL` 30 -> ~500, and a non-zero
   `WALL_LEDGE_SLOPE`). Cheap, and the numbers above show it is *necessary* at the
   new speed scale regardless — but on its own it only buys the low-rpm end, and
   it reverses a deliberate 2026-07-06 owner design decision ("no ledge: the rim
   IS the edge"), so it wants a human check-in.

My read: (1) is the real fix — a top aligned with the surface contacts flush and
is not driven at all, which closes the loop without touching measured geometry.
(2) is needed either way at the new speed scale, but is not sufficient alone.
The geometry audit is done and is a dead end; do not repeat it.

One more thing the audit is worth on its own: `tip_r_curv_mm` should probably
be re-derived as the **edge-fillet** radius (a local circle fit near the flat's
outer edge) rather than a 2 mm sagitta through the flare, independently of any
of this. It is currently harmless because flat tips never leave the facet
regime, and it is exactly the "matters if they enter the cap regime" risk the
predecessor doc flagged.

---

## 6. Owner verdict (same day) and what it changed

The owner reviewed §3 and confirmed the physics rather than the pathology:

> "Maybe ringing out is the correct behavior? … that bowl design is too small
> to contain battling tops running at 8,000 RPM (ball and needle would be
> fine) but flat would absolutely run around the bowl and climb out."

**Measured, and their prediction holds exactly.** Same body, same μ, tip
geometry swapped, canonical rip launch, frame ON, `C_ROLL=0.085`:

| tip | stock stadium (`K_WALL=30`) | `K_WALL=500` |
|---|---|---|
| needle (0.2 / 0.5) | stays in 3k→20k, 0.1-0.5 m path | same |
| ball (0.5 / 5.0) | in at 3k/8k, **out at 14k/20k** | in at all rpm, 10 m paths |
| flat (4.343 / 8.563) | **out at every rpm** (1.7-2.3 s) | in at all rpm, 5.5-19 m paths, sleeps out 16-36 s |

So bit archetype decides containment — which is the behaviour the whole
initiative was after. `K_WALL = 30` mm/s²/mm is separately confirmed as a
leftover from the pre-frame speed scale (it holds ~250 mm/s; these tops orbit
at 800-930).

The owner also settled the spin-life question: their own testing gives
**20-45 s on a well-balanced combo**, so the sim's 27.5 s driving flat bit is
in range and `c_roll = 0.085` stands. The earlier ~77 s figure is not the
comparison for a top that is actually running.

### The new acceptance measure: the flower, and it does NOT appear

> "One of the things that would be a good measuring stick is the 'flower
> pattern' that emerges from an attack-type bit like flat … rise up from the
> bowl and descend again in a sort of triquetra/trinity knot-like shape. If
> flat doesn't do that in our sim, there's probably something up."

Implemented as `telemetry.rosette()` (apoapsis detection → petal count, azimuth
advance, apoapsis/periapsis excursion) and wired into the telemetry report.
**Measured: excursion 1.005 with the frame on, 1.022 with it off** — i.e. the
radius varies by well under 1%. There is no rosette in either model. Petal
counts are meaningless at that excursion and are reported alongside it for
exactly that reason.

What the trace shows instead (flat bit, 8000 rpm, `R_BOWL=200`,
`BOWL_WALL_SLOPE=0.8`, apron 0.12, `R_WALL=280`, `K_WALL=500`):

| t (s) | 0 | 3 | 5 | 7.5 | 13.5 | 16 | 20 | 21 → 30 |
|---|---|---|---|---|---|---|---|---|
| r (mm) | 95 | 208 | 285 | 296 | 279 | 149 | 59 | **~50, parked** |
| \|v\| (mm/s) | 446 | 982 | 1274 | **1667** | 709 | 579 | 170 | **2** |
| lean (°) | 0 | 2.1 | 2.3 | 2.8 | 5.2 | 9.9 | 15.0 | 19-21 |

Three separate wrong things, all visible at once:

1. **Pinned, not orbiting.** The wheel drive pumps tangential speed until the
   wall stops it, then keeps pumping — 1667 mm/s pressed against the boundary.
   `v_r` stays near zero throughout; the orbit tracks its equilibrium radius
   adiabatically instead of ringing around it.
2. **Enlarging the stadium does not help.** Swept `R_BOWL` 100→320,
   `BOWL_WALL_SLOPE` 0.5→1.2, `BOWL_PROFILE_EXP` 1.5/2.5, apron 0.05→0.20,
   apron width 80/140 mm — **every** combination lands at excursion ≤ 1.04. The
   top always runs out to the wall, because once it is on the gentle apron the
   in-plane pull (`g·z'/(1+z'²)` ≈ 1160 mm/s² at slope 0.12) would need
   r ≈ 620 mm to hold 850 mm/s. The apron is a one-way trap without the return
   rail.
3. **The late phase collapses rather than spiralling.** Between t=20 and t=21
   speed drops 170 → 2 mm/s and the top parks at r≈50 with 20° lean for the
   remaining 10 s of its life. That is the *same* pocket-park bistability as
   §3: once world lean reaches ~20° the lean azimuth precesses, the drive
   direction rotates with it, and net travel averages to nothing.

**Diagnosis.** All three trace to one gap, the same one already named in §5:
the spin axis never tilts onto the local surface. Measured lean is 1-4° while
the slope-relative lean is 20-40°, so the contact azimuth stays pinned to the
downhill direction and the drive is a constant tangential push instead of a
direction that rotates with the top's own precession. The alignment torque
does exist — the friction force's radial component gives
`dθ/dt = h·μN/(I·ω)` ≈ 1.5 °/s at 8000 rpm — but the top escapes the bowl in
under 4 s, so it never acts. A drive whose direction rotates at the precession
rate is, I believe, precisely what draws the petals; a drive locked tangential
can only draw a circle.

That makes "give the spin axis a route to align with the local surface normal"
(§5 item 1) not one of several options but **the** next piece of work, and the
flower is now a directly measurable pass/fail for it.

### Landed alongside this section

- `telemetry.rosette()` + a `rosette:` line in the telemetry report, with a
  `FLOWER` / `no flower` verdict (excursion ≥ 1.25 and petals ≥ 2).
- `R_WALL_MM` (defaults to `R_BOWL_MM`, a strict no-op) splitting the stadium
  into centre dish / gentle apron / boundary wall, so `wall_probe`'s spring and
  strike physics no longer fire across the whole apron. This is the plumbing
  the enlarged stadium needs; the geometry itself is deliberately NOT changed
  yet, because resizing it while the frame is off would cost a gate re-anchor
  for no behavioural gain, and resizing it with the frame on does not produce
  the flower (point 2 above).

---

## 7. Reproducing everything above

`.venv/bin/python` (the system `python3` has no numpy). Turn the frame on with
`SLOPE_CONTACT_FRAME = 1` in `sim/params.py`, or `setattr` on a loaded params
module. Scratch harnesses were session-local; each measurement is a
`battle.simulate_battle` call on a single-body spec plus the observable named in
the table. The gate suite runner `sim/run_gates.sh` prints one PASS/FAIL line
per gate with wall time (~13 min total on this machine).
