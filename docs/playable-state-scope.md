# Playable-State Scope

CLAUDE.md's mandate for autonomous build agents is to push Arc/Collider as far toward a
genuinely playable state as reasonably possible, using each unit's acceptance-criteria doc
as an objective checkpoint. This doc is the other half of that mandate: what "playable"
covers, and — just as important — what it explicitly doesn't, so an unsupervised agent
doesn't drift into adjacent-but-out-of-scope work.

---

## The ladder

1. **Unit 1 — Feel Gate.** LANDED 2026-06-30. One top in a bowl, headless score + Godot
   visualization.
2. **Unit 2 — Two-body collision.** Gate: `docs/unit-2-acceptance-criteria.md`.
3. **Unit 3 — Win conditions + load→battle→result loop.** Gate:
   `docs/unit-3-acceptance-criteria.md`.
4. **Unit 4 — Read-only derived-stats panel.** Gate: `docs/unit-4-acceptance-criteria.md`.
5. **Beyond Unit 4 — the actual "playable" stretch.** No numbered gate; keep going as long
   as the work is clearly in the spirit of the items below and nothing on the out-of-scope
   list. Examples of what belongs here: a real load-your-own-design UI flow (file/folder
   picker in Godot, not just a CLI arg); a basic title→select→battle→result screen flow;
   validating Units 2-4 hold up across the variety in `Community Designs/` (different part
   counts, materials, roundness/lobe ranges) and cross-checking the physics model against
   `Calibration Data/SwitchPro/`'s real measured friction/collision data (both dev-time
   only, per CLAUDE.md's BYO-assets invariant); a simple hot-seat two-player loop or a
   dumb (non-learning) AI opponent for solo play, per the original MVP loop design. Treat
   this tier as genuinely open-ended — the point is to keep improving playability, not to
   stop at a checklist.

## Near-term concrete target: the OP Accelerator showcase

Separate from the ladder above, there's a specific artifact the accelerator application
already committed to: a video showing a 3D design running in the sim, then a live metal
print of that same design battling under matching conditions — sim and reality agreeing.
Units 1-3 (a working load → battle → result loop against real geometry) are what make that
showcase filmable. Treat "can this produce that showcase" as a sanity check on whether the
ladder above is progressing in the right direction, not as a hard ceiling on how far to
push past it.

---

## Explicitly out of scope right now (check in with Erah before building any of these)

- **Zephyr / attribution machinery** — fork-lineage hashing, provenance DAG, royalty
  routing, deposit/signing flows. Deliberately deferred: feel-validation needs zero Zephyr,
  and Zephyr only gates *public release*, wired in later as a thin layer once the game is
  confirmed fun. Not a gap in this repo's spec — a sequencing decision already made.
- **The Inertia registry/marketplace** — deposit a design, browse/fork others' designs,
  attribution-native discovery. Logged as a post-application side-project, not currently
  scheduled.
- **Native print-on-demand POS / payment splitting** — a separate piece of the accelerator
  PoC, not Arc/Collider's job.
- **Multiplayer, netcode, matchmaking, ranked play** — no product decision exists yet.
- **Meta-progression, collection, accounts, save data beyond a single local session** — no
  product decision exists yet.
- **Additional game modes beyond a basic 1v1 battle** (e.g. a future "Conquest" mode) —
  explicitly logged as 1+ year, back-pocket vision; the current product is scoped as a
  single flagship mode, not a multi-mode sandbox yet.
- **Bundling or shipping any 3D design file or third-party calibration data**, or
  referencing a specific trademarked product/brand/character name (e.g. "battling-top",
  "Burst Evolution", "MFB", any Marvel character name, "Takara Tomy"/"TT", "Hasbro")
  anywhere in code, UI copy, filenames, or commit history that ships — see CLAUDE.md's
  "zero bundled top designs" invariant. `Community Designs/` and `Calibration Data/`
  exist to develop and test against, never to ship from.

If work naturally leads toward one of these (e.g. Unit 3's load flow makes "what if it
just pointed at a registry" tempting), that's a sign to stop and ask, not to keep going —
these are boundaries Erah has drawn deliberately, not items nobody's gotten to yet.
