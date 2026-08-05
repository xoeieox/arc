# Spin decay + recoil remediation — Phase A landed, and what to drive next

**Date:** 2026-08-05
**Status:** Phase A step 1 LANDED (commit `0834022`, pushed to origin/main, gate 11/11).
Steps 2-5 NOT started.
**Predecessor:** `docs/handoffs/2026-08-04-spin-decay-and-recoil-diagnosis.md` — read it
first for the original diagnosis. **Several of its conclusions are corrected below.**

---

## 0. Mandate for the session picking this up

**Drive straight through the remaining physics work.** Do not stop between steps to ask
whether to continue, and do not defer an implementation because it is large — workload is
not a reason to hand back. The owner has given standing authorization to proceed through
steps 2-5 below.

The limits that still apply:

- `docs/playable-state-scope.md`'s out-of-scope list (Zephyr/attribution, the registry,
  payments, multiplayer, extra game modes) still needs a human check-in.
- Each step lands with its own gate evidence, and `git push origin main` in the same turn
  once its gate(s) and the umbrella no-regression checks are green.
- Nothing here licenses a *new* physics initiative beyond steps 2-5. If a step reveals a
  sixth thing, land steps 2-5 first and write it up.

Use `.venv/bin/python` (the system `python3` has no numpy).

---

## 1. What landed

`sim/tipcontact.py` gained two mechanisms, both **strictly default-off** —
`c_roll = 0.0` and `d_rim = 0.0` reproduce the previous model bit-for-bit, so criteria 1-9
including criterion 8 (the `battle.py` scalar-port parity check, 1e-9) pass unchanged.
**No game code was modified.**

- **`traverse_torque(q, omega_body, geom, N, c_roll)`** — traverse (rolling) resistance.
  The contact sweeps around the tip's contact circle of radius
  `a_c = contact_offset_body`, and each sweep loads/unloads the material irreversibly.
  Power `= c_roll·N·|ω₃|·a_c` ⇒ constant-magnitude torque ⇒ `dω₃/dt = −c_roll·N·a_c/I₃`,
  a **linear** spin-down. `c_roll` is a dimensionless hysteresis loss fraction.
- **`patch_radius(..., d_rim)`** — compliant rim. Past flush the load rides an annular
  crescent of radial width `d_rim/sin θ` instead of a zero-area rim point. With
  `d_rim > 0` the flush angle is *derived* (`sin θ_f = d_rim/r_flat`) rather than the
  `THETA_FLUSH = 0.03` magic constant.

`sim/score_tipcontact.py`: criteria 10 and 11 plus self-test S5 (severed traverse must
fail crit 10a). **11/11 PASS.** Full rationale in
`docs/tipcontact-acceptance-criteria.md`'s 2026-08-05 changelog.

Measured at `c_roll = 0.085` on the PagodaCalm fixture, 8000 rpm, standalone:
spin life **75-109 s** (owner-confirmed real target ~77 s), constant-rate backbone
(first-half/second-half rate ratio **1.000**), needle/flat stamina spread **11-20×**.

---

## 2. Corrected diagnosis — read this before touching anything

The predecessor doc's mechanism is **right in outcome, wrong in mechanism**, and the
difference changes what to build.

**It says** remaining tip friction "cannot drain spin" because the lever is a few mm.
**Actually** the lever is fine — `μ·N·r_flat` is a −156 rpm/s ceiling. The real mechanism
is **slip collapse**: every force in the model dissipates through *slip*, so all of them
go silent at rolling. Measured on PagodaCalm, contact slip collapses **3118 → 2.8 mm/s**
as the top settles onto its rim, and with aero disabled spin parks at **6300 rpm draining
−0.1 rpm/s indefinitely**. `K_DRAG_RESID` at 8.5× the Unit-1 constant was not compensating
for a *weakened* drain — it was substituting for one that goes to **exactly zero**.

The rigid flush-facet patch is zero at every lean a real settled top holds (measured
**20.9°** PagodaCalm, **5.3°** THE FIST vs `THETA_FLUSH` = 1.72°), which disables the
drilling drain **and** the Contensou coupling at the same time. That second casualty
matters: Contensou is what produces the high-rpm "burnout" the owner describes.

### Two hypotheses tested and FALSIFIED — do not re-derive these

1. **The settled lean is not the local dish slope.** Tops settle at r ≈ 8-12 mm where the
   dish is 0.02-0.04°. The 20.9° is genuine world lean. *(But see §3 — the slope is still
   the real-world mechanism, just not via this route.)*
2. **It is not a tippe-top PE inversion.** PagodaCalm does measure
   `r_eff = com_h − r_curv·cos α_f = −1.17 mm`, but at 20.9° lean it is in the **facet
   regime** (α_f = 30.5°), where the contact solve never consults `r_curv`. Verified:
   forcing `r_curv = r_flat` changes the trajectory not at all, and `h(θ)` is *restoring*
   there.

### What actually sets the settled lean

The model puts the contact point at the **full facet radius the instant the top tilts at
all** — a perfectly rigid plate tipping onto its downhill edge. Friction on that lever
drives lean up until gravity balances it. Measured, same body, tip swapped only:

| `r_flat` | 0.2 | 0.5 | 1.5 | 3.0 | 4.343 |
|---|---|---|---|---|---|
| settled lean | 0.5° | 2.2° | 7.4° | 14.7° | 20.9° |

Settled lean ≈ `0.57 · atan(r_flat/com_h)` across the whole range.

---

## 3. The owner's experiential anchor (the reality check that reframed this)

Full text in **mem.db key `research/arc-flat-bit-real-behaviour`** — read it
(`sqlite3 ~/Tools/mem.db "SELECT content FROM memories WHERE key='research/arc-flat-bit-real-behaviour'"`).
Summary:

- **A flat bit does NOT sit flush and sleep.** Two routes to rim contact: the stadium dish
  is concave and the top stays gyroscopically **upright**, so an upright top on a *slope*
  contacts on the **edge** of its circle — and that edge drives it around the stadium like
  a wheel. And even on a genuinely flat surface, a level launch **jitters** (the
  spinning-coin rattle) and travels through that jitter. It resists sitting flat, catches
  edges, and loses a lot of energy doing so.
- **Decay shape:** gentle at high rpm (**burnout** — too fast to get traction), steeper
  through the middle, gentle finish. Not a straight line, and definitely not
  fast-drop-then-tail.
- **~77 s from an average 8000 rpm launch on a wide flat bit is confirmed realistic.**
- **The ~22× needle-to-flat stamina spread is accepted as plausible.**

**Therefore: rim contact is CORRECT. The bug is that rim contact dissipates nothing.**
Do not "fix" this by making tops sleep flush — that was an earlier wrong turn this session,
and it produced the right number (−104 rpm/s) by the wrong mechanism.

Caveat on the −98 rpm/s anchor: SwitchPro's mass/inertia/μ are measured, but the decay
curve is their formula's *output* (linear to machine precision = a computed line, not
sampled data). The owner's 77 s is the stronger validation; the two agree.

---

## 4. What to build, in order

### Step 2 — slope-relative contact frame (`battle.py`)

The load-bearing behavioural fix, and already a documented approximation
(`docs/tipcontact-acceptance-criteria.md`, "Explicitly not covered here": lean is measured
against the **world vertical**, not the local dish normal).

Real: top upright, surface tilted ⇒ rim contact ⇒ wheel drive around the stadium.
Sim: top leaned 20°, surface flat ⇒ rim contact ⇒ parked in the middle.

Measure lean against the local dish normal so an upright top on the slope reads as
rim-contacting and a top in the flat centre reads as flush. Note `contact_tilt_factor`
already compares `b.lean` against `K_SURF_TILT·atan(dish_slope(r))` for exactly this
reason — the patch/contact path is the inconsistent one. This is also the prerequisite for
the burnout curve shape: Contensou needs a patch large relative to slip, i.e. near-flush
contact, which only happens once "flush" means *flush to the local surface*.

### Step 3 — turn the mechanisms on in `battle.py`, drop the fake aero

`battle.py::_contact_torque_force` is a hand-maintained **scalar port** of
`tipcontact.py`, gated by criterion 8 at 1e-9. Port `traverse_torque` and the `d_rim`
branch of `patch_radius` into it, keeping parity green. Then drop `K_DRAG_RESID` from
6.0e-4 toward a genuine aero residual (Unit-1's `K_DRAG` = 7.0736e-05 is the analytically
derived scale). Expose `c_roll` / `d_rim` on the tuning surface (`sim/tuning.py`).

`c_roll = 0.085` is a **provisional, uncalibrated** starting value — same convention as
`K_VKICK`/`K_QUAKE_*`. Flag it as such in the code.

### Step 4 — re-anchor the affected gates

`score_drive.py`, `score_solo.py`, `score_stadium.py`, `score_collision.py`,
`score_wall.py`, `score_airtime.py`, `score_quake.py`. Spin life and recoil feed
essentially everything. Expect real re-anchoring, with measured bases in docstrings and
doc changelogs — the Phase B (2026-07-19) landing is the template.

### Step 5 — recoil (the predecessor doc's Phase B)

`K_LOBE_SPIN = 0.004` was honestly refit down from 0.015 against a sim whose tops were
already spin-starved. **Re-derive it only after steps 2-4 land** — its input is currently
collapsed, so any fit made now is fitted to the bug. Target: two rims meeting at ~2000 mm/s
relative surface speed should produce large separation forces.

### Then — performance re-measure

The predecessor doc's §5 Phase C and §7 (contour-test/dynamics split, owner-greenlit).
Both directions move: battles get *cheaper* (fewer rubbing contacts, faster resolution),
solo gets *more expensive* (realistic decay keeps spin high, raising substep counts —
measured: a 40 s solo went 2.1 s → 12.6 s as drag was reduced). Re-measure before deciding
whether the split is still worth building.

### Later, separately — the jitter/rattle

The owner's framing: the rattle is the **micro version** of "collisions knock tops into the
air where they have to contact something on their way back down" — same tree as the
existing vertical-DOF airtime substrate, which is where it should live. Its own phase, its
own gate. The owner is sensitive to sim speed and playability here.

---

## 5. Validation methodology (from the predecessor doc — still binding)

Colliding tops are **chaotic**: path deviation vs a fine-substep reference is
*non-monotonic* (an 8° substep cap lands closer to the 1° reference than a 4° cap does).
**Path comparison is not a valid accuracy metric.** Use distributional / behavioural
observables:

- time-to-resolution, ring-out rate, hits-per-battle
- collision impulse distribution
- RPM-at-30s split by bit type
- `telemetry.py` tells (parked fraction, revolutions, radial occupancy)
- decay-curve *shape*: gentle → steeper → gentle, not a straight line and not ω²

Measurement technique that worked well this session: monkeypatch at the **scorer/harness**
level (wrap `battle._contact_torque_force`, swap `tc.patch_radius`) rather than adding test
hooks to the model — the same discipline the existing self-tests use.

---

## 6. Open risks and unaudited threads

- **`c_roll = 0.085` is uncalibrated.** Provisional. Phase C (video / SwitchPro) pins it.
- **Needle life may be unrealistically long.** Traverse-only gives a needle ~1669 s. A
  genuine aero residual should floor the long-lived end; verify after step 3 rather than
  assuming.
- **`tip_r_flat_mm` measurement is unaudited and suspicious.** `analyze.py::tip_metrics`
  takes the max radius within `TIP_BAND_FLAT_MM = 0.35` mm of the lowest point, clamped to
  `TIP_R_FLAT_CLAMP = (0.2, 4.5)`. PagodaCalm reads **4.343**, just under the ceiling. If a
  slightly domed bit overreads its facet, settled lean and every `a_c`-scaled drain shift
  with it. Worth an audit pass; not done.
- **`tip_r_curv_mm` is a flare measurement, not contact curvature.**
  `r_curv = (r_h² + h²)/(2h)` with `h = TIP_BAND_CURV_MM = 2.0` fits a sphere through the
  bit's overall flare (PagodaCalm: 8.56 mm), which is not the edge-fillet radius that
  governs contact near the rim. Harmless while tops stay in the facet regime; matters if
  they enter the cap regime.
- **`battle.py`'s contact offset still uses `min(r_flat, r_curv·sin(lean+LEAN_0))`** where
  `tipcontact.py`'s exact solve gives `max(...)` — a different surface. Pre-existing and
  documented, but it interacts with everything above.
- **Perf guardrails:** `score_builder.py` crit5 (live-preview budget < 1.0 s) is known to
  measure ~1.2 s on this machine under long-session load — environmental, confirmed by a
  git-stash A/B, but re-check on a quiet machine. Battle-mode preload/timeout slowness is
  pre-existing and separately tracked.

---

## 7. Reproducing this session's measurements

Scratch scripts were session-local. Everything is reproducible with `.venv/bin/python`
against `props.json` (PagodaCalm) and `props_ref_b.json` (THE FIST):

- **Torque split by term:** wrap `battle._contact_torque_force`, project each term onto
  world z via R(q) row 2, bucket by time window.
- **Aero-off decay:** `params.K_DRAG_RESID = 0.0` on a reloaded `params` module, then
  `battle.simulate_battle` on a single-body spec.
- **Standalone tip runs:** `rigidbody.rk4_step` + `tipcontact.make_torque_force_fn(...)`,
  `dt = 4e-4`, launch lean ~0.5°, 8000 rpm. `dt = 2e-4` is the gate's sphere-ladder value
  and is unnecessarily fine for leaned-top runs.
- **Patch-model A/B:** swap `tc.patch_radius` for the duration of a run.
