# Arc — CLAUDE.md

Arc is a 3D battling-tops physics game and the flagship product of the Inertia platform.
Zephyr attribution PoC: CAD/STEP fork-lineage is the attribution primitive (fork a top
design, print it, attribution routes along the fork graph).

Inertia = the registry/platform. Collider = the open-source physics sim (this repo's
Python engine, the developer surface). Arc = the game that uses Collider.

OP Accelerator application submitted 2026-06-30. This is now the primary build focus.

---

## Architecture invariants (hard rules)

**Python handles ALL physics.** No game-engine physics. No rigid-body solver from Godot.

- `sim/precompute.py` — STL combo folder -> `{mass, I_spin, com_height_ratio, r_theta[360]}`
- `sim/simulate.py` — props JSON -> ODE integration -> trajectory JSON
- `sim/score.py` — trajectory JSON -> pass/fail on the 5 feels-real criteria
- These three form the **Collider** open-source tool. Headless-testable, no Godot required.

**Godot handles rendering and input ONLY.** It reads trajectory JSON and visualizes.
It DOES NOT compute physics, apply forces, or own game state. The feel gate is:
run Python sim -> Godot visualizes it -> does it look alive?

**Combo manifest = folder of STL parts + material inferred from filenames.**
`metal`/`steel`/`iron` etc. in the filename -> steel (7.85 g/mm³), else plastic (1.20 g/mm³).
Parts share a CAD coordinate origin - NO per-part alignment logic. Validated on two real designs.

**No direct Anthropic API.** All LLM calls go through `call_claude_cli()` / ClaudeQueue if
ever needed. No `ANTHROPIC_API_KEY` in scripts.

---

## Tier-0 reference numbers (do not author these — read from geometry)

Established 2026-06-30 via combo analysis (`/home/jellyfish/battling-tops-stl/analyze.py`):

```
                    PagodaCalm    THE FIST
  parts                    4           4
  total mass            44.6g       101.5g
  I_spin             1.568e+04   4.720e+04 g*mm^2
  roundness              0.060       0.113
  contact lobes              8          18
  COM height ratio       0.242       0.285
  bit tip                 flat        flat
```

PagodaCalm = light grounded smooth defender. THE FIST = heavy spiky high-stamina attacker.
Archetype separation is clean. These numbers are the ground truth for sim parameter tuning.

Test tops on BRIX: `/home/jellyfish/battling-tops-stl/`
- `PagodaCalm/` — 4-part combo folder
- `THE FIST/` — 4-part combo folder (Bit/ subfolder has MetalFlat bit)
- `analyze.py` — the precompute tool (trimesh + numpy)
- `.venv/` — virtualenv with trimesh, numpy, matplotlib

---

## Build order (riskiest first)

1. **Unit 1 - Feel Gate** — ONE top in a bowl; spin/orbit/decay/topple. Headless score + Godot
   shell. If one top isn't alive, two won't be. This is the ONLY real unknown. (CURRENT)
2. Unit 2 - Two tops + r(theta) collision (knockback + spin-steal)
3. Unit 3 - Win conditions + load->battle->result loop
4. Unit 4 - Read-only derived-stats panel (every number read from geometry)

---

## Physics model (Unit 1 target)

Simplified precession model — no full gyroscopic tensor. Makes it feel real without
true physics integration.

State: `(x, y, spin, lean_angle, lean_az, wobble_phase)`

Rules:
- `dspin/dt = -k_drag * spin^2` (quadratic drag; spin in rad/s)
- Drift velocity: `v += k_prec * lean_angle * spin * perp(lean_az) * dt`
- Bowl wall restoring force when `r > R_bowl`
- Wobble grows as spin falls: `lean_amplitude = lean_0 + k_wobble * max(0, 1 - spin/spin_0)^2`
- Topple when `spin < spin_topple`

Tunable parameters (the search space for the agentic loop):
- `k_drag` — spin decay coefficient (range: 1e-6 to 1e-3)
- `k_prec` — lean-to-velocity scaling / precession sensitivity (range: 1e-4 to 0.1)
- `k_wobble` — wobble growth rate (range: 0.05 to 2.0 radians)
- `spin_topple` — death threshold in rad/s (range: 1.0 to 20.0 rad/s)

---

## Feels-real checklist (the five automated gate criteria)

Scored by `sim/score.py` from `trajectory.json`. All five must pass.

1. **Orbits/drifts** - top moves; doesn't sit still
2. **Spin decays realistically** - neither instant nor eternal (10s < T_half < 90s)
3. **Topples convincingly** - wobble grows before death; lean > 20° in final 2s
4. **I_spin response** - higher I_spin top has tighter orbit (smaller mean radius)
5. **COM height stability** - higher COM ratio topples sooner

---

## Repo layout (target after Unit 1)

```
sim/
  precompute.py    # STL folder -> props.json
  simulate.py      # props.json -> trajectory.json
  score.py         # trajectory.json -> pass/fail on 5 criteria
  params.py        # tunable constants (k_drag, k_prec, k_wobble, spin_topple)
  run_all.py       # pipeline: folder -> precompute -> simulate -> score
godot/
  project.godot
  main.tscn
  Top.gd           # reads trajectory.json, animates sphere
  Bowl.gd          # decorative bowl mesh
  HUD.gd           # spin rate label
CLAUDE.md
README.md
```

---

## lapis-pm conventions

- All code reaches main via worker -> PR -> /pm-pr-review
- PM (this session) does NOT edit code directly
- Bind targets in `erah/arc` (Forgejo org/repo)
