# Arc Physics Tuning Guide

For hands-on tuners: everything the Collider sim treats as a feel/physics
constant is now a dial you can move, save, and share — no code required.
The shipped defaults in `sim/params.py` never change when you tune; a config
is a JSON overlay applied per-run, so experiments are always reversible and
a config file fully describes "your physics".

## In-game (the settings panel)

- **Physics Tuning…** on the title screen, or **Tuning…** on the setup
  panel, opens the panel. 39 dials in 5 groups; hover a name for what it
  does. Sliders cover the sensible range; the number field accepts any exact
  value (including outside the slider range — ranges are advisory).
- During setup, every tweak **re-simulates your live preview line** within
  half a second — you can watch a dial change the trajectory in real time.
  Stadium dials also reshape the rendered dish itself.
- **Save** writes `<repo>/tuning/<name>.json`. **Load**/**Delete** manage
  saved configs. The current state autosaves to `tuning/_active.json` and is
  restored next launch; **Reset all to defaults** returns to pure shipped
  physics (and the autosave clears).
- The active config rides on every preview and match. The effective values
  are also recorded inside every match/preview JSON (`trajectory.params`),
  so a saved replay is always reproducible.

## Sharing a config

Send the JSON file — that's it. A config is a **full snapshot** of all
dials, so it reproduces the same physics on any machine with the same Arc
version, even if the shipped defaults move later. Drop a received file into
`<repo>/tuning/` and it appears in the panel's Load list.

## Headless (no game needed)

```bash
# the full catalog: names, ranges, defaults, descriptions
python sim/tuning.py --spec

# validate a config + see what it changes
python sim/tuning.py --check tuning/myconfig.json

# run a full match under a config (any combo folders or props JSONs)
python sim/match.py --top P1=/path/to/comboA --top P2=/path/to/comboB \
    --tuning tuning/myconfig.json --out match.json

# two-body canonical scenario / custom scenario JSON
python sim/battle.py --props-a props.json --props-b props_ref_b.json \
    --tuning tuning/myconfig.json --out battle.json

# behavior tells off any trajectory (revolutions, parked %, radial occupancy)
python sim/telemetry.py battle.json
```

A config file is either a bare dict — `{"E_RESTITUTION": 0.8}` — or the
panel's envelope (`{"format": "arc-tuning-v1", "tuning": {...}}`). Unknown
names and non-numbers fail loudly; nothing is silently ignored.

## Dial groups, briefly

| Group | What lives there |
| --- | --- |
| Collision & Recoil | restitution, gear-tooth strike gain (spin/shape → impulse), spin-steal, knockback decay |
| Tip Drive & Movement | how the bit converts spin into travel: drive gain, rolling resistance, bite/climb, default tip friction & patch size |
| Wall Strike | rim-hit restitution, strike threshold, climb-out threshold, spin scrub |
| Stadium | bowl radius/slope/profile, ring-out radius, dish rolling resistance, surface-tilt lean |
| Spin & Stamina | residual drag, tip torque drain, wobble growth/frequency, topple thresholds |

## Two starting recipes (the known complaints)

**"Recoil is underweighted."** Raise `E_RESTITUTION` (0.55 default; the
bounce of every hit) and `K_LOBE_SPIN` (0.004; how much RPM and blade shape
add to the impulse — the "attackers hit HARD" dial), and lower `K_IMP_DAMP`
(0.1; how fast the floor eats knockback — lower carries the recoil farther).
`K_LOBE_REST` adds shape-dependent springiness on top; `WALL_RESTITUTION`
does the same for rim hits. The gate's probe already lands a ~1.3× harder
first hit.

**"A flat tip should travel, not park."** (Phase B, 2026-07-19: travel now
comes from the SAME Coulomb friction that drains spin — the unified
tip-contact model, `sim/tipcontact.py` — so the old drive dials are gone.)
The slick-floor dial is `MU_TIP_SCALE` (1.0 default; friction is a
tip-material × floor-material pair, and this is the floor side — at 0.5 the
gate's probe launch travels 1.7× as far with 3.4× the late-life movement).
`A_PATCH_MAX_MM` (1.0) caps the elastic spinning-patch: smaller = grippier
and less upright drilling drain; bigger = flat tips glide freer but grind
spin faster when parked upright. `K_GRV_DAMP` is rolling resistance on the
grounded channel; `MU_TIP_DEFAULT`/`TIP_R_*_DEFAULT_MM` cover unmeasured
bits. Travel direction, magnitude, and the rolling ceiling all emerge from
slip geometry now — physics, not dials.

When a config feels right, `python sim/score_*.py` runs the automated gates
against DEFAULTS only, so your config can't break them — but running
`sim/telemetry.py` on tuned trajectories is the honest way to compare a
config against measured expectations before proposing it as the new default.
Proposing a config as the new shipped default = a normal code change to
`sim/params.py`, which then has to clear every gate.
