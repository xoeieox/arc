# Bit-Tip Drive — Acceptance Criteria

Gate: `sim/score_drive.py` (exit 0 iff all six criteria pass). Like the unit
gates, these thresholds are a starting proposal tuned against the two Tier-0
references, not settled physics — but the *shape* of each criterion is the
contract.

## The failure this exists to prevent

Before the drive landed, a top translated for ~5 seconds after launch (decaying
impulse velocity), then sat still spinning in place with falling RPM. Nothing
converted spin into travel. In reality the bit's tip shape determines how spin
and friction turn into motion around the stadium: a flat tip rides its rim and
wanders aggressively, a needle stays planted, rubber grips hard and trades
lifetime for speed.

## The model (sim/battle.py; simulate.py deliberately frozen)

A leaned top contacts the bowl at a point offset `a_tip` from its spin axis:

```
a_tip   = min(tip_r_flat, tip_r_curv * sin(lean + LEAN_0_RAD))   [mm]
tau_tip = mu_tip * m * g * a_tip                # Coulomb tip torque
drain   : dspin/dt -= sign(spin) * K_TIP_TORQUE * tau_tip / I_spin   (unthrottled)
drive   : a_cmd = K_TIP_DRIVE * (tau_tip / I_spin) * a_tip, along
          sign(spin)*(sin psi, -cos psi) + small outward bias (psi = lean_az),
          slip-faded and hard-capped at the rolling ceiling |v_drv| <= |spin|*a_tip
```

The drive lives in its own velocity channel (`vx_drv/vy_drv`, emitted per step
as `vdx/vdy`) so the ceiling never eats collision knockback. The drain is the
energy source: translation is always paid for out of spin (<10% of the drain at
the ceiling), which also moves most of battle.py's spin decay from the authored
quadratic onto the physical Coulomb term (`K_DRAG_RESID` keeps the remainder).
`tip_r_flat_mm` / `tip_r_curv_mm` / `mu_tip` are measured from the bit mesh by
`sim/analyze.py` (`tip_metrics`), never authored; combos without a measurable
bit get documented defaults (defaults-not-zero, so an unknown bit still moves).
`simulate.py` keeps the original single-K_DRAG law: the Godot pipeline runs
battle.py for everything, and the Unit-1 gate stays byte-identical.

## Criteria

1. **Sustained travel** — Reference A solo (3000 rpm, quiet launch): every 10s
   window of [5s, 0.9·death] has mean |v| ≥ 5 mm/s, some window reaches
   ≥ 20 mm/s, and no 3s stretch sits within a 5mm RMS radius while spin is
   healthy. *Dynamic self-test:* the same metric must FAIL with
   `K_TIP_DRIVE=0` (proves it catches the original translate-then-park bug).
2. **Tip-response ordering** — identical body, three tips (point/flat/rubber):
   mid-life mean speed strictly increases (≥10% per step) and lifetime strictly
   decreases (rubber ≤ 0.75× point) — the calibration corpus'
   mobility-vs-stamina tradeoff, from tip fields alone. *Self-test:* swapping
   point and rubber tip fields must swap the measured ordering.
3. **Energy ledger** — from emitted steps only, outside wall contact: total
   ½I·spin² + ½m|v_drv|² never rises, and each step's drive-KE gain fits the
   drain budget alpha·a_tip·I·|spin|·dt. *Self-test:* a fabricated trajectory
   with rising drive KE at constant spin must FAIL.
4. **Rolling ceiling** — |v_drv| ≤ 1.05·|spin|·a_tip at every emitted step,
   with a_tip rebuilt by the scorer from emitted lean + body tip metadata.
   *Self-test:* a fabricated 2×-ceiling step must FAIL.
5. **Spin cost** — driven |spin(t)| never exceeds the residual-drag-only
   baseline (the drain is really there), and battle-side t_half stays in
   (10, 90)s for BOTH reference fixtures.
6. **Umbrella no-regression** — `score.py` (on the frozen Unit-1 fixture),
   `score_collision.py`, `score_match.py`, `score_stats.py` all still exit 0.
   (`score_collision.py` criterion 2's decay baseline was repaired to
   integrate the combined quadratic+Coulomb law numerically — the one landed
   scorer this change touches.)

## Landed numbers (2026-07-03, K_TIP_TORQUE=0.6, K_DRAG_RESID=1.5e-5,
K_TIP_DRIVE=4.0, K_TIP_DAMP=1.0, TIP_DRIVE_BIAS_RAD=0.25)

- Reference A (flat 4.34mm tip): min/max 10s-window speed 7.4/46.0 mm/s,
  t_half 47.8s, topple death at 63.8s. Reference B (defaults): t_half 50.2s.
- Tip triplet on the Reference A body: point 1.7 mm/s / 287s life;
  flat 41.4 mm/s / 50s; rubber 125.1 mm/s / 24s.
- Collision gate crit-4 contour margin with the drive on: 53% (was 17%).
