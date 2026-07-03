# Unit 3 — Win Conditions + Load→Battle→Result Loop: Acceptance Criteria

Same spirit as `docs/unit-2-acceptance-criteria.md`: an objective, headless, anti-gameable
gate so this unit has a stopping condition an agent can run against without a human
judgment call in the loop. `docs/collider-design-brief.md` §7 already specifies the *how*
for the match-structure half (piecewise-deterministic segments, snapshot-and-inject on
each launch, replay-from-log) — read that first. This doc covers the two things §7
explicitly leaves open: the win-condition rule, and the load-time contract.

A `sim/score_match.py` implementing this (mirroring `score.py`/`score_collision.py`'s
`[PASS]`/`[FAIL]` report format, exit 0 iff all criteria pass) is Unit 3 deliverable work,
not pre-built here.

---

## Win conditions (the rule §7 left unspecified)

Two ways a top loses, both derivable from the physics engine's existing per-top output —
no new physics, per §7's own constraint:

- **Ring-out.** A body's center crosses a fixed arena-boundary radius `R_out` (a single
  documented constant, `R_out > R_bowl`, not authored per-top). The bowl wall in the Unit 1
  physics model (`k_prec`/restoring force at `r > R_bowl`) already resists this — ring-out
  is what happens when a collision's knockback overcomes that restoring force.
- **Sleep-out.** A body's spin drops below `spin_topple` — Unit 1's existing death
  threshold, not a new one invented for this unit.

A match's winner is whichever body has not ring-out'd or sleep-out'd when the other has.

---

## Criteria (all must pass)

**1. Ring-out fires on geometry alone, not spin/lean state.**
PASS if ring-out triggers exactly when a body's center crosses `R_out`, and does not
trigger for a body still inside `R_out` regardless of how low its spin or how large its
lean angle is. Ring-out and sleep-out are independent conditions — don't let one leak into
the other's trigger logic.

**2. Sleep-out reuses Unit 1's threshold, doesn't invent a new one.**
PASS if sleep-out fires iff `spin < spin_topple` (the same constant Unit 1's topple
criterion already uses) and not earlier or later than that.

**3. Every terminal state maps to exactly one defined result.**
Enumerate the reachable terminal states: one body ring-outs, one sleep-outs, both trigger
on the same step (simultaneous), or neither triggers within a defined match timeout. PASS
if each of these maps to a single, documented result value — no state exists where the
result is ambiguous or falls through to undefined behavior. If there's a tie-break rule for
the simultaneous case (e.g. "higher remaining spin at the tie step wins"), it must be
written down and covered by criterion 5's self-test, not left implicit in code.

**4. Multi-launch segments are deterministic on replay.**
Per design-brief §7, a match is reproducible from initial designs + an ordered launch-event
log + a seed. PASS if replaying the same log twice on the same machine produces the same
terminal result and the same winning condition (ring-out vs. sleep-out), within whatever
numeric tolerance the underlying ODE integration already uses — §7 already flags
cross-platform bit-exact determinism as out of scope, so same-machine determinism is the
bar here, not cross-machine.

**5. Load path takes no bundled default — this is the BYO-assets contract, tested.**
Per CLAUDE.md's "zero bundled top designs" invariant, the load step must require an
explicit combo-folder path for every top entering the match (CLI arg, config file, or
whatever load surface exists) and fail loudly — a clear error, not a silent fallback to a
shipped example design — when a path is missing or points at nothing valid. There is no
"default top." Community Designs/ may be used to *exercise* this path during development
(load several different folders from there, confirm each produces distinct derived props
and battles correctly) but the loader itself must not hardcode or ship any of them.

---

## Anti-gaming self-test (run first, before scoring anything real)

- **Never-triggers case:** construct a fake trajectory where neither body's `r` ever
  exceeds `R_out` nor either body's `spin` ever drops below `spin_topple`. Assert the match
  decider returns "no winner / not yet resolved" — not a fabricated winner picked from
  noise (e.g. whichever body happened to have marginally lower spin at an arbitrary cutoff).
- **Simultaneous-death case:** construct both bodies crossing their death condition on the
  same step. Assert the decider returns the documented tie-break result, not a crash and
  not an arbitrary/unspecified pick.
- **Bundled-default case:** invoke the load step with no path (or an invalid one) for a top.
  Assert it errors, and specifically assert it does *not* silently proceed with any STL
  found in the repo (this is the regression test for the BYO-assets invariant — the exact
  failure mode that would quietly reintroduce a shipped default).

---

## What this does not cover

Multiplayer/network play, matchmaking, ranked play, and additional game modes (e.g. a
future "Conquest" mode) are a later, much larger scope — see
`docs/playable-state-scope.md`'s out-of-scope list. This unit is a single local match
between two locally-loaded designs, nothing more.
