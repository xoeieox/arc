# Physics Tuning — Acceptance Criteria

Gate: `sim/score_tuning.py` (exit 0 iff all 5 criteria pass). Run:

```
python sim/score_tuning.py            # uses props.json + props_ref_b.json
```

## What this unit is

A tuning surface over the battle physics: every hand-tunable constant in
`sim/params.py` is cataloged in `sim/tuning.py` (`PARAM_SPECS`) with a group,
an advisory range, and a plain-language description. A config is a flat JSON
dict `{PARAM: value}` applied to the loaded params module at run time —
`params.py` is never edited, the gate-fit defaults stay authoritative, and a
config file is a complete, shareable description of a physics variant.

Consumers:

- **Godot settings panel** (`godot/scripts/SettingsPanel.gd`): grouped
  sliders + exact-entry fields; save/load/delete named configs in
  `<repo>/tuning/` (gitignored); autosaves the active state to
  `tuning/_active.json` and restores it on launch. Every change re-fires the
  live setup preview, so a slider tweak is visible in the trajectory line
  within ~0.5s. Stadium-geometry dials also re-shape the rendered dish
  (`Arena.apply_geometry`) so the picture stays the surface the sim runs on.
- **Pipeline** (`sim/arc_pipeline.py`): any request may carry
  `"tuning": {...}` and/or `"tuning_file": path`; new `tuning_spec` mode
  writes the catalog JSON the panel renders.
- **Headless** (the SwitchPro workflow): `battle.py --tuning cfg.json`,
  `match.py --tuning cfg.json`, `tuning.py --spec/--check`. See
  `docs/tuning-guide.md`.

The motivating complaints (owner, 2026-07-06): collision recoil reads far too
weak for the contact types and tops in contest, and flat-type tips barely
translate — on real smooth ground an untilted flat-tip launch travels
linearly without parking, and tilt *adds* speed. The fix strategy is not one
more agent-authored retune; it is handing the dials to the people who can see
the target behavior. Criteria 3 and 4 pin the dials that answer those two
complaints so they can never silently detach from the sim.

## Criteria

1. **Catalog integrity.** Every `PARAM_SPECS` entry names a real numeric
   constant in `params.py`; its default lies inside its advisory range; its
   description is non-empty and its group is declared. No blocklisted
   constant is exposed (solver-stability knobs `DT`, `DT_SUB`,
   `CONTACT_ROT_MAX_DEG`, `N_SUB_CONTACT_MAX`, `CONTACT_GATE_MARGIN_MM`,
   `BETA_DEPEN`, `LAMBDA_REG_MM_S`; gravity; the frozen Unit-1 orbit model).
   The must-expose set (the dials the panel exists for — restitution,
   gear-tooth gain, knockback decay, tip drive/damping, wall restitution,
   stadium slope, stamina) is fully covered.
2. **Default identity.** An empty override dict AND a full snapshot of the
   defaults (what the panel saves as a config) both reproduce the untouched
   baseline trajectory bit-for-bit. The panel being open changes nothing.
3. **Recoil authority.** Raising `E_RESTITUTION` 0.55→0.95 + `K_LOBE_SPIN`
   0.004→0.012 and dropping `K_IMP_DAMP` 0.5→0.1 lands a first-collision
   kick (summed |Δv| across both bodies) ≥1.10× the default on the canonical
   Tier-0 head-on. The recoil dials genuinely reach the collision.
4. **Movement authority.** Dropping `K_TIP_DAMP` 0.3→0.02 and raising
   `K_TIP_DRIVE` 0.12→0.4 makes a solo top travel ≥1.10× farther over 12s,
   including strictly farther in the late-life window (t>6s) — it keeps
   moving instead of parking. The movement dials genuinely reach the tip
   drive.
5. **Loud contract + reproducibility.** Unknown parameter names, non-numeric
   values, non-finite values, and `R_OUT_MM <= R_BOWL_MM` all raise
   `ValueError` (no silent typo'd configs). A config round-tripped through a
   file replays the inline-dict result bit-for-bit.

Anti-gaming self-tests (run first, scorer exits 2 on failure): the crit-3/4
effect detectors must NOT fire across two identical-config runs (determinism
guard — "tuned beats default" can't be noise), and the crit-1 checker must
flag a poisoned catalog entry smuggling in a blocklisted solver constant.

## Non-goals / boundaries

- Ranges are advisory UI bounds, not clamps — the exact-entry field and raw
  JSON accept out-of-range values on purpose (expert use). Validation is
  about *names, numbers, finiteness, and geometric coherence* only.
- Solver constants stay unexposed: changing the integrator step reads as a
  physics change and would poison tuning conclusions.
- Configs are local files (gitignored `tuning/`); sharing is sending the
  JSON. No registry, no accounts, no cloud sync (scope doc).
- The umbrella no-regression rule: all pre-existing gates must stay green
  with NO config active, since defaults are untouched by this unit.

## Changelog

- 2026-07-06 — Unit landed (5/5 PASS): 39 params across 5 groups; panel +
  pipeline + headless CLI + this gate. Autopilot smoke extended: stage 20
  builds the panel from a live `tuning_spec` fetch and tags the match
  request with a default-valued override (`AUTOPILOT TUNING: panel ok`).

## Changelog — 2026-08-05: traverse-resistance dials added

Two dials for the spin-decay remediation's opt-in mechanisms, both shipping
at 0 (off) so the catalog change is behaviour-neutral and criterion 2's
default-identity replay is unaffected:

- **C_ROLL** — traverse (rolling/hysteresis) resistance. The only dissipative
  term in the contact model that does *not* work through slip, and therefore
  the only one that survives once a tip settles into rolling. Drives BOTH the
  spin-axis torque and its translational counterpart from one coefficient
  (`tipcontact.traverse_torque` / `traverse_force`).
- **D_RIM_MM** — compliant-rim indentation depth. Above 0 the load-bearing
  patch thins like `d_rim/sin(lean)` instead of snapping to zero past ~1.7°,
  which keeps the drilling drain and the Contensou coupling alive at real
  settled leans.

Both are uncalibrated (`C_ROLL = 0.085` is the measured candidate) and both
were measured against the slope-relative contact frame, which ships disabled —
see `docs/handoffs/2026-08-05-slope-contact-frame-measurements.md`. Catalog
size 45 -> 47.

## Changelog — 2026-07-19: Phase B — drive dials retired, floor dials added

The "Tip Drive & Movement" group lost its authored-drive dials
(K_TIP_DRIVE/K_TIP_DAMP/TIP_SAT_MM/TIP_SAT_EXP/TIP_DRIVE_BIAS_RAD/
K_TIP_BITE/TIP_BITE_DEFAULT, plus Spin & Stamina's legacy K_TIP_TORQUE) —
the unified contact model computes travel from the same friction that
drains spin. New dials: MU_TIP_SCALE (global floor-friction multiplier —
friction is a tip x floor pair and this is the floor side; the new "flat
tips should travel" lever, measured 1.7x travel at 0.5) and A_PATCH_MAX_MM
(elastic spinning-patch cap, the Phase-C calibration surface). crit4's
GLIDE_CONFIG is now {MU_TIP_SCALE: 0.5, K_DRAG_RESID: 3e-4} and its probe
launch carries tangential momentum (a quiet drop gave damping dials
nothing to act on). MUST_EXPOSE updated accordingly.
