# How Other Physics Engines & Games Handle Spinning-Top / Gyroscopic Rigid Body Physics

Research survey for Arc's Unit 1 (single-top feel gate) and Unit 2 (two-top collision)
physics work. Conducted via multi-agent deep research: 22 sources fetched across 6 search
angles, 89 claims extracted, 25 claims adversarially verified (3-vote), 16 confirmed / 9
refuted as overreach.

*Compiled 2026-07-01.*

## 1. How others implement spinning-top/gyroscopic physics

**Full tensor math is the academic baseline; games rarely implement it directly.** The
canonical treatment ([MIT OCW 16.07, Lecture 30](https://ocw.mit.edu/courses/16-07-dynamics-fall-2009/99f271d601bb3d9d04e8b8ce0c73cb7a_MIT16_07F09_Lec30.pdf))
derives the full coupled spin/precession/nutation system from Euler's equations — this is
the "ground truth" that simplified models approximate away. **Confirmed (3-0)**: unsteady
top motion is a genuinely coupled nonlinear system; steady-precession simplifications (like
Arc's) are valid approximations only under specific assumptions.

**Engine-native solvers (Jolt/PhysX/Bullet) generally don't simulate gyroscopic precession
out of the box.** Godot 4's Jolt docs, directly checked, contain nothing on spinning tops,
gyroscopes, or external-physics-driving-rendering patterns (confirmed 3-0 by direct fetch).
PhysX offers axis-locking via zero/infinite inertia on a principal axis — a hard constraint,
not simulated precession.

**Bottom line:** three postures exist — (a) full tensor derivations in academic contexts,
(b) engine solvers that don't natively do precession, and (c) from-scratch simplified
physics written by developers who reject engine solvers entirely. Arc sits in (c), which is
a validated, precedented approach, not an outlier — see BattleBeyz below.

## 2. Prior art for headless-simulate-then-render architectures

**MuJoCo's own visualization architecture is the closest validated analog to Arc's
pipeline.** Confirmed (3-0): MuJoCo explicitly separates physics (`mj_step`) → scene
population (`mjv_updateScene`, populates an `mjvScene` struct) → rendering (`mjr_render`).
Arc's `trajectory.json` handoff is a stricter, file-based variant of the same pattern —
physics owns state, an intermediate data structure fully describes what to draw, renderer
never touches physics state.

**UnrealRoboticsLab (MuJoCo physics + Unreal rendering)** is real threaded prior art — a
separate physics thread feeds a snapshot struct (`FMjRenderSnapshot`: position, quaternion,
velocity, sensor data, frame ID, sim time) to the render thread under a mutex. This is
architecturally live/threaded rather than file-based like Arc's, but the snapshot struct's
field list is a good reference for what Arc's `trajectory.json` schema should contain
per-frame.

**A CGI 2024 paper** ([arXiv:2407.12486](https://arxiv.org/abs/2407.12486)) argues for
decoupling physics onto a separate node feeding multiple rendering clients (client-server
N-1 architecture) — conceptual validation that "physics as independent authority, renderer
as consumer" is an established pattern, even though that paper targets collaborative XR,
not single-player games.

## 3. Failure modes / numerical stability nuances Arc should watch for

- **Regularize friction near zero slip velocity.** Confirmed (3-0): naive Coulomb friction
  (`F = -µN·v_P/|v_P|`) is undefined at `v_P=0`. The fix is a continuous regularized form:
  `F = −µN·v_P/√(vP_X² + vP_Y² + Λ²)`. A decaying top passes through near-zero slip
  velocity repeatedly as it settles — exactly where this bites numerically. Directly
  relevant to Arc's bowl-wall/tip-contact friction.
  ([arXiv physics/0507198](https://arxiv.org/pdf/physics/0507198))

- **Point-contact vs. finite-contact-patch friction is a qualitative modeling choice, not
  just quantitative.** A true point-contact tip produces *zero* friction torque about the
  vertical axis by construction; only a finite-radius contact patch (Contesou-Guravlev
  model) produces nonzero torsional friction torque. If Arc treats the tip as a point,
  `k_drag` is implicitly standing in for a physically-absent term — fine, but worth knowing.

- **Semi-implicit integration beats naive high-order methods for oscillatory systems.**
  Confirmed (3-0): RK4 loses energy over time in oscillatory systems; semi-implicit Euler
  conserves energy better on average despite being lower-order — why most real-time engines
  use it. Supports keeping `sim/simulate.py`'s integration simple rather than reaching for
  RK4 if drift appears.

- **Gimbal lock is a real risk for Euler-angle-style state.** Confirmed (3-0, independently
  corroborated beyond Wikipedia): the root cause is that the Euler-angle-to-rotation map
  isn't a local homeomorphism at singular configurations. Arc's `(lean_angle, lean_az)`
  2-parameter tilt encoding is more robust than full 3-axis Euler angles, but watch for this
  if any future unit needs full 3D orientation (e.g., a top toppling completely onto its
  side).

- **Non-principal-axis wobble damping has real precedent** as amplitude/spin-rate-dependent
  energy dissipation (Quillen et al. 2019, viscoelastic ellipsoids) — directionally
  supports Arc's `wobble_amplitude` growth-near-death model, though it's not a formula to
  copy directly.

- Jolt's docs note symplectic-Euler integration gives inherent damping even at damping=0
  (confirmed 2-1, but scoped specifically to motor constraints, not all rigid bodies) —
  informative context on what stability behavior Arc's custom integrator doesn't get "for
  free" from an engine.

## 4. Notable reference implementations

**[BattleBeyz](https://github.com/TheRickyZhang/BattleBeyz) is the single most relevant
find in this research.** Confirmed (3-0), verified against the actual `CMakeLists.txt`: a
from-scratch C++ battling-top-style physics game with **zero external physics libraries** — no
Bullet, no PhysX, no engine rigid-body solver. This independently validates Arc's exact
architectural bet ("Python handles ALL physics, no game-engine physics"). Worth a direct
code read before designing Unit 2's collision model.

**[World battling-top Organization forum](https://worldbeyblade.org/Thread-Physics-of-Spins-Stealing)**
has a community "gear-meshing" model for spin-steal: opposite-spinning tops' contact points
behave like meshing gears, transferring momentum from the faster to the slower spinner.
This is the only source addressing spin-steal mechanics directly — useful as a design
hypothesis for Unit 2, but it's forum-sourced and wasn't adversarially verified, so treat it
as something to playtest against your feels-real criteria rather than literal physics.

A phenomenological 3D contact-friction model
([arXiv:2007.12713](https://arxiv.org/pdf/2007.12713)) computes three separable friction
loads at a contact interface — slide force, roll torque, spin torque. The paper doesn't
discuss tops/bowls specifically (a claim extrapolating that was refuted), but the
three-component decomposition is a reasonable structural checklist for Unit 2's collision
model, which needs both a knockback (slide) force and a spin-transfer (spin torque) term.

## Claims investigated and refuted (don't trust these as stated)

Of 25 verified claims, 9 were killed as overreach — the underlying quotes were usually
real, but generalized beyond what the source supports:

- A commonly-cited steady-precession formula misstated *which* term is dropped as
  negligible (claimed θ², actually φ̇²) — always re-derive rather than trust a secondary
  paraphrase.
- "Rolling friction, not air drag, dominates top slowdown" — the source studied a spinning
  **disc** (Euler's-disk edge contact), not tops with point/conical-tip contact; doesn't
  generalize.
- Tippe-top three-regime stability classification — contained a notation error and an
  unsupported "independent of spin rate" claim.
- "Physics engines commonly lacked gyroscopic torque support" — scoped to one engine's
  (Unreal Chaos) anecdote, not engines generally.
- Erin Catto's lightweight gyroscopic-torque algorithm is real, but the claim that it
  "validates simplified precession models generally" is interpretive overreach.
- UnrealRoboticsLab claims about thread separation and snapshot structs were technically
  accurate but the framing comparing them to Arc's architecture overreached.

## Source quality summary

| Source | Quality | Angle |
|---|---|---|
| [MIT OCW 16.07 Lecture 30](https://ocw.mit.edu/courses/16-07-dynamics-fall-2009/99f271d601bb3d9d04e8b8ce0c73cb7a_MIT16_07F09_Lec30.pdf) | primary | academic foundations |
| [Frontiers in Physics (Lázár et al. 2020)](https://www.frontiersin.org/journals/physics/articles/10.3389/fphy.2020.584294/full) | primary | academic foundations |
| [PMC4123768 — spinning disc](https://pmc.ncbi.nlm.nih.gov/articles/PMC4123768/) | primary | academic foundations |
| [Wikipedia — Gimbal Lock](https://en.wikipedia.org/wiki/Gimbal_lock) | secondary | academic foundations |
| [Toptal — Video Game Physics III](https://www.toptal.com/developers/game/video-game-physics-part-iii-constrained-rigid-body-simulation) | blog | academic foundations |
| [Gaffer On Games — Integration Basics](https://gafferongames.com/post/integration_basics/) | blog | engine-native rigid body |
| [Godot Docs — Using Jolt Physics](https://docs.godotengine.org/en/latest/tutorials/physics/using_jolt_physics.html) | primary | engine-native rigid body |
| [NVIDIA PhysX Manual](https://docs.nvidia.com/gameworks/content/gameworkslibrary/physx/guide/3.3.4/Manual/RigidBodyDynamics.html) | primary | engine-native rigid body |
| [UnrealRoboticsLab](https://github.com/URLab-Sim/UnrealRoboticsLab) | secondary | sim/render architecture |
| [MuJoCo Docs — Visualization](https://mujoco.readthedocs.io/en/stable/programming/visualization.html) | primary | sim/render architecture |
| [arXiv 2407.12486 — Decoupled Edge Physics](https://arxiv.org/abs/2407.12486) | primary | sim/render architecture |
| [BattleBeyz](https://github.com/TheRickyZhang/BattleBeyz) | secondary | failure modes / stability |
| [Jolt Physics Docs](https://jrouwe.github.io/JoltPhysics/) | primary | failure modes / stability |
| [arXiv 1210.7538 — Tippe Top friction models](https://arxiv.org/pdf/1210.7538) | primary | failure modes / stability |
| [arXiv 2002.06335](https://arxiv.org/pdf/2002.06335) | primary | failure modes / stability |
| [arXiv 1901.01439 — Wobble damping](https://arxiv.org/pdf/1901.01439) | primary | failure modes / stability |
| [arXiv physics/0507198 — Tippe Top gyroscopic balance](https://arxiv.org/pdf/physics/0507198) | primary | failure modes / stability |
| [Box2D/Box3D announcement post](https://box2d.org/posts/2026/06/announcing-box3d/) | primary | open-source reference impl |
| [World battling-top Organization forum](https://worldbeyblade.org/Thread-Physics-of-Spins-Stealing) | forum | contact mechanics |
| [arXiv 2007.12713 — 3D friction loads](https://arxiv.org/pdf/2007.12713) | primary | contact mechanics |

Excluded (returned zero usable claims, rated unreliable): `iopscience.iop.org/article/10.1088/1361-6404/ab9930/meta`, `beyblade.fandom.com/wiki/Spin_Absorption`.

## Actionable implications

**Unit 1 (feel gate):** Your quadratic spin-decay + precession-drift model is
architecturally sound and precedented — the main risk areas surfaced are the zero-slip-
velocity friction singularity (regularize it) and the point-vs-patch contact choice (know
what `k_drag` is implicitly compensating for). Semi-implicit integration remains the right
instinct over RK4.

**Unit 2 (collision):** Read BattleBeyz's collision code directly — it's the closest
working analog anywhere. Use the WBO forum's gear-meshing spin-steal model as a playtest
hypothesis, not ground truth. Structure the `r(theta)` collision response around the
three-component friction decomposition (slide/roll/spin) since Unit 2 needs both knockback
and spin-transfer terms. Watch for the same friction singularity at the instant two tops'
contact-point relative velocity crosses zero (e.g., head-on collisions).
