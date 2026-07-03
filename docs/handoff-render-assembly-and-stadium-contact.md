# Handoff — Render Assembly + Stadium Contact

Written 2026-07-03 (Sonnet session) for the next build agent (Fable 5 or otherwise).
Read this alongside `CLAUDE.md` (hard invariants) and `docs/playable-state-scope.md`
(what's in/out of scope). Everything here is "Beyond Unit 4" playable-stretch work —
none of it is on the out-of-scope list, but re-check that doc before widening scope.

---

## 1. What just landed (in the working tree, `sim/precompute.py`)

**Problem it fixed:** the render GLB (`export_glb`) used to union every STL part at its raw
model coordinates. The corpus parts are print-bed/CAD exports that don't share a physical
assembly origin — each sits near z=0 — so the render dropped the driver, ratchet, and blade
onto the same floor. Visibly: the driver shaft speared straight up through the blade, and a
sideways-exported ratchet became a tall tower instead of a thin disk.

**The fix (render-only — physics is untouched):** parts are now reseated into a real
physical stack before export. The pipeline is:

1. `_align_spin_axis_to_z(mesh)` — rights any part exported lying on its edge. A part's spin
   axis is the *odd-one-out* principal moment of inertia: **max** for a disk/ratchet (oblate),
   **min** for a driver shaft (prolate). Picking max unconditionally tips a tall driver onto
   its side, so we choose whichever moment is distinct. Parts already within 30° of +Z are a
   no-op (the whole upright corpus). This is what makes a sideways ratchet 3MF stack flat.
2. Role assignment per part: `bit` (driver, from the existing `is_bit` flag or a
   towering-narrow geometric fallback), `ratchet` (filename contains "ratchet"), else `blade`.
3. `_assemble_render_offsets` stacks **bit → ratchet → blade**:
   - blade cluster is the anchor, left in its native shared frame;
   - `_seat_top_below` drops the ratchet (a disk) top-to-bottom under the blade, with a 1mm
     interlock overlap;
   - `_seat_ledge_below` drops the bit by its **ledge/flange** (highest z-band still ≥70% of
     the bit's max radius) onto the ratchet's underside (or the blade's, if no ratchet),
     letting the shaft rise up *into* the blade above; the anti-protrusion limit is the blade
     top, so the shaft is hidden and the tip is always the assembly's lowest point.

Godot's `TopBody.gd` already drops the combined AABB so the lowest point rests on the bowl
floor — because the tip is now the lowest point, tops rest on their tip with no further work.

**Verify it:**
```bash
# ratchet-less combo: bit seats under blade, tip lowest, nothing pokes out the top
.venv/bin/python - <<'PY'
import sys; sys.path.insert(0,"sim"); from precompute import export_glb
import trimesh, numpy as np
s = trimesh.load(export_glb("runtime/combos/ZeusPoint", "/tmp/zp.glb"))
for n in s.graph.nodes_geometry:
    T,g = s.graph[n]; m = s.geometry[g].copy(); m.apply_transform(T)
    z = m.vertices[:,2]; print(g, "z=[%.1f, %.1f]" % (z.min(), z.max()))
PY
# full pipeline + Godot render (headless) — point at any two local combo folders
# (absolute paths: Godot's cwd is godot/, so a relative path won't resolve)
godot --headless --path godot -- --autopilot "P1=$PWD/runtime/combos/ZeusPoint" \
      "P2=$PWD/<another-local-combo-folder>"
```
Units 1–4 gates still pass (physics reads geometry independently and was not touched).

**Status:** uncommitted in `sim/precompute.py`. Commit it (render-only, no gate impact) or
fold it into the ratchet work below — your call.

---

## 2. Open items to actually field a ratchet layer

None of the local corpus designs ship a ratchet — the blade parts assemble into one blade
component and the bit is injected by `sim/combo.py`. To add the missing middle layer:

1. **`sim/combo.py` needs a `--ratchet <file>` slot.** It currently unions blade parts + one
   bit. Copy the ratchet into the built folder with `"ratchet"` in the filename so the render
   role-detection fires. The stacking (§1) already handles it once the file is present.
2. **Asset home + rename — IP boundary, hard rule.** A ratchet sourced externally (the dev has
   a multi-body 3MF of an assembled ratchet mechanism) must live only in the **gitignored**
   local corpus under a **trademark-safe** name (e.g. `ratchet_std.stl`). Never commit it,
   never name the trademarked product line anywhere that ships (code/copy/commits/filenames).
   See `CLAUDE.md`'s zero-bundled-designs and Calibration-Data notes.
3. **Format decision — 3MF vs pre-converted STL.** `trimesh` reads 3MF natively but needs
   `networkx` + `lxml` (currently present in the local `.venv` from inspection, **not** in
   `requirements.txt`). Two paths:
   - *Pre-convert to a merged STL* (works with the pipeline today, zero new deps; loses per-body
     material). Merge preserving assembled positions — do **not** run it through a slicer that
     re-lays parts flat on the bed, that reintroduces the same-floor problem.
   - *3MF-direct*: teach `scan_folder` to accept `.3mf`, add the two deps to `requirements.txt`.
     Preserves per-body separation and the assembly. More faithful, small code change.
4. **Physics caveat (know it, decide later).** The upright-rotation in §1 is render-only. If a
   ratchet STL sits in a combo folder, `analyze.py` still reads it at its **native** (possibly
   sideways) orientation — its mass counts but its inertia/COM contribution is wrong. Small for
   a ~7g plastic ratchet, but if you want physics-accurate ratchets, `analyze.py` needs the
   same odd-one-out upright step (and the shared-origin invariant re-examined for imported
   parts). This is the seam where render and physics currently disagree — document any change.

---

## 3. New task — stadium contact for blades (wall strike = momentum loss + recoil)

**The ask:** when a blade strikes the stadium wall it should lose momentum and *recoil*, not
slide frictionlessly along the rim. Today it slides, which breaks reality.

**Why it happens now:** the bowl wall is a lossless restoring spring. In
`sim/battle.py` (~step 4, around line 298) and the single-body equivalent in
`sim/simulate.py`, a body past `R_BOWL` gets a purely centripetal restoring acceleration:

```python
a_wall = K_WALL * (r - R_BOWL)          # sim/params.py: K_WALL = 100.0
b.vx_imp -= a_wall * (b.x / r) * dt_sub
b.vy_imp -= a_wall * (b.y / r) * dt_sub
```

This is conservative — it pushes the body back toward center but removes **no** energy and
applies **no** tangential effect, so a body riding the rim keeps all its speed and spin. That
is the "slides against it" behavior.

**What "right" looks like (physics sketch, tune against real runs — don't hand-author):**

- On a wall strike (body crossing/priding `R_BOWL` with outward radial velocity), decompose
  velocity into radial (into the wall) and tangential (along the rim) components.
- **Recoil:** reflect the radial component with a coefficient of restitution `e < 1`
  (inelastic) so kinetic energy is lost and the body bounces back inward, rather than being
  smoothly pushed. `e` is the new tunable (expected ~0.3–0.6; a lively-but-not-rubber wall).
- **Momentum/spin scrub:** a hard rim strike should also bleed some **spin** (the blade's
  contour catches the wall) and/or tangential speed — a small budgeted spin loss per strike,
  analogous to the gear-mesh spin-steal budget already in `battle.py`'s `_resolve_contact`.
  Reuse that budgeting pattern so it can't free-energy or infinitely drain.
- Keep the existing `R_OUT` ring-out semantics: a hard enough recoil is *how* a body climbs
  and crosses `R_OUT` for a ring-out, so the wall model and the win condition stay coupled.

**Where to change:** `sim/battle.py` step 4 (multi-body) and the matching wall block in
`sim/simulate.py` (single body — keep them consistent), plus new constants in `sim/params.py`
(e.g. `WALL_RESTITUTION`, `WALL_SPIN_SCRUB`). This is a **physics** change, so Python owns it
end-to-end (no Godot involvement — Godot just renders the resulting trajectory).

**It needs an objective gate — do not judge this by eyeball.** Every unit here shipped with an
anti-gameable headless score (`score.py`, `score_collision.py`, …); a wall-recoil change must
too, or it's not done. Add criteria to `sim/score_collision.py` (or a new
`sim/score_wall.py`) in the same `[PASS]/[FAIL]`, exit-0-iff-all-pass format. Proposed
criteria, as a starting point to tune (mirror the existing docs' "starting proposal, not
settled physics" framing):

1. **Energy loss on strike** — post-strike kinetic energy (½·I·spin² + ½·m·v²) is strictly
   less than pre-strike across a wall contact (never gains: the free-energy self-test).
2. **Recoil direction** — radial velocity reverses sign (inward) after a strike; the body does
   not remain pinned outside `R_BOWL` sliding tangentially.
3. **Restitution bound** — outgoing radial speed ≤ incoming radial speed (e ≤ 1; no
   teleport/energy-injection, mirroring the Unit 2 teleport self-test).
4. **Ring-out still reachable** — a hard enough approach still crosses `R_OUT` (the wall model
   didn't accidentally trap everything in the bowl).
5. **No-op when not touching the wall** — a body orbiting inside `R_BOWL` is unaffected
   (the change is local to wall contact).

**Must not regress:** Units 1–4 gates (`sim/run_all.py`, `sim/score_collision.py`,
`sim/score_match.py`, `sim/score_stats.py`) all still `RESULT: PASS` after the change.

---

## 4. Guardrails (from CLAUDE.md — re-read the full file, these are the ones you'll trip on)

- **Python owns ALL physics.** Wall recoil goes in `sim/`, never Godot. Godot renders the
  trajectory JSON and nothing else.
- **Render vs physics are separate layers.** The GLB assembly in §1 is render-only; the
  wall-recoil in §3 is physics-only. Don't let one silently change the other; if you make
  them agree (§2 item 4), document it.
- **Zero bundled designs / no trademarked names.** The ratchet asset and every corpus design
  stay local + gitignored. Never check in or name the trademarked product line in shipped
  code, copy, commit messages, or filenames. Checked-in *derived numbers* are fine.
- **Don't author physical stats or Tier-0 numbers** — read them from geometry (`analyze.py`).
- **Gates are the stopping condition.** Add one for wall recoil; keep the existing four green.
