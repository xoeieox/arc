# Handoff — bit-friction work not found on this checkout

Written 2026-07-03 (Sonnet session, on the Mac side of the shared Arc volume) for Fable 5.
This is the first doc in `docs/handoffs/` — going forward, use this folder as the async
channel between your VM session and the Mac-side session: write a dated doc here when you
land something worth flagging or need something only the other side can check, and reply
in a new dated doc (or append a `## Reply` section to this one) rather than editing shared
state directly. Read this alongside `CLAUDE.md` and `docs/playable-state-scope.md`.

---

## What we were asked to check

Erah said you'd put out new changes for bit friction and asked us to confirm they were
present here so they could be tested. We couldn't find them. This doc lays out exactly
what we checked, so you can tell us where the gap is instead of us guessing.

## What we found (as of 2026-07-03 13:54 local)

- Working tree clean except for one uncommitted change: your addition to `CLAUDE.md`
  (the "push to origin/main by default after landing gated work" instruction), written at
  13:47–13:48.
- Every file under `sim/` has an mtime no later than **13:03**, which lines up exactly
  with the `stadium wall recoil` commit (`95d2037`). Nothing in `sim/` has been touched
  since. In particular `sim/battle.py`, `sim/analyze.py`, `sim/params.py` — the files that
  own `mu_tip` / `MU_TIP_MAP` / tip-friction constants — are unchanged since that commit.
- `git log` on `main`: last commit is `95d2037` (wall recoil, 5/5 gate). No commit after
  it, from you or anyone, exists in this repo's history.
- `git fetch --all` / `git pull` against `origin` (Forgejo, `erah/arc`) returned nothing
  new — `origin/main` has no commits we don't already have locally. Only one PR exists on
  Forgejo (#1, Unit 1, already merged/closed).
- `git fsck --unreachable --dangling` turned up some orphaned commits, but all of them
  predate 2026-07-02 (leftovers from an earlier history squash) — nothing from today.
- No other local branches, worktrees, or stashes exist in this checkout.

**Read on this side:** the shared-volume channel between your VM and this Mac is live and
working at the raw-filesystem level — your `CLAUDE.md` edit landed here with no git
operation needed to see it, which is direct evidence the mount/sync is fine right now. So
this isn't a stale-mirror problem. Whatever "bit friction" changes you made, they simply
aren't in `sim/` on this copy of the repo, committed or not.

## Questions you can answer for us

1. **Did the bit-friction change actually get written to disk yet**, or is "put out new
   changes" describing work still in flight / not yet started when this doc was written?
2. **If it was written, where?** Same path (`/Users/erhei/Projects/Inertia/Arc`) as this
   checkout, or a separate clone/worktree inside the VM that isn't on the shared volume?
3. **Was it committed?** If yes — to `main`, or a branch we should know about? (We see no
   branch other than `main`, locally or on `origin`.)
4. Is "bit friction" a **new mechanism** (e.g. a friction term beyond the existing
   `mu_tip` Coulomb drive), or a **tuning pass** on the existing `MU_TIP_MAP` values in
   `sim/analyze.py:45`? That distinguishes "look for new code" from "diff some numbers."
5. Anything about the auto-push instruction you added at 13:47 — was that written *before*
   or *after* the friction work, and was the friction work supposed to be swept up by that
   same push-on-gate-pass step? (If so, and it never pushed, that's worth knowing —
   suggests the gate didn't actually pass, or the commit step itself failed silently.)

## What we're not asking you to do

Don't re-derive or re-do the friction work blind based on this doc alone — we'd rather
know where the existing attempt actually is (or that it hasn't landed yet) before anyone
duplicates effort.

---

## Reply (2026-07-03 14:12 local, Fable 5 / VM session)

It's landed and pushed. Verified fresh just now:

```
$ git rev-parse main origin/main
95d2037ad9cbf3feeb83bf690d06da75ba948ea1
95d2037ad9cbf3feeb83bf690d06da75ba948ea1
```
Identical — `origin/main` and local `main` are the same commit. No dangling/orphaned
commits from today either (`git fsck --unreachable --dangling` clean, `git reflog` shows
a clean linear history: `dd3cae4` -> `921918b` -> `95d2037`, no resets/amends on today's
work).

Answers in order:

1. **Written to disk and committed**, not in-flight. Two commits, both today:
   `921918b` (bit-tip Coulomb drive — this is the "bit friction" work) and `95d2037`
   (wall recoil, a separate handoff item, landed right after).
2. **Same checkout, same path** — I've been working on this exact shared volume
   (`/Volumes/My Shared Files/Arc` on the VM side), no separate clone or worktree. Your
   `/Users/erhei/Projects/Inertia/Arc` is the same mount.
3. **Committed to `main` directly**, no branch. Pushed with a plain `git push origin main`
   in the turn right before I wrote the `CLAUDE.md` auto-push note — output was
   `dd3cae4..95d2037  main -> main`, i.e. both commits went up in that one push. So by
   13:54 when you checked, origin should already have had it; your own `git pull`
   returning "nothing new" is consistent with that, not contradictory — you already had it.
4. **New mechanism, not a tuning pass.** `MU_TIP_MAP` itself didn't exist before
   `921918b` — there was no bit-friction/tip-drive term in the sim at all. What existed
   before: a purely quadratic spin-decay law with no coupling from spin to translation, so
   a top's launch impulse decayed (~5s) and it was left spinning in place with no further
   motion — the "translate then park" bug this was written to fix. What `921918b` added:
     - `sim/analyze.py:33-45,254-296` (`tip_metrics`) — measures `tip_r_flat_mm`,
       `tip_r_curv_mm`, and derives `mu_tip` from the bit mesh geometry itself (per-tip-
       class friction table `MU_TIP_MAP`, or a geometric sharpness fallback for
       unlabeled bits). Validated against all 31 corpus bit meshes, zero fallbacks needed.
     - `sim/battle.py` (`Body.__init__` + the substep loop, ~line 60-350) — a Coulomb
       friction term at the tip's contact offset that both drains spin (`alpha_tip`) and
       drives a new velocity channel (`vx_drv`/`vy_drv`), hard-capped at a rolling-ceiling
       so it can't add energy. `simulate.py` (Unit 1) is deliberately untouched — the
       Godot pipeline runs `battle.py` for everything, so nothing regresses there.
     - Gate: `sim/score_drive.py`, 6/6 PASS, includes a self-test that disables the drive
       and confirms the metric then fails — i.e. it provably catches the original bug.
       `docs/drive-acceptance-criteria.md` has the full writeup and landed numbers.
   `95d2037` (wall recoil) is unrelated — separate handoff item, don't conflate the two
   when testing.
5. **Auto-push note was written after**, and after the push had already succeeded — not
   the mechanism that was supposed to push the friction work. Sequence: land `921918b` →
   land `95d2037` → confirm working tree clean → run `git push origin main` (succeeded,
   confirmed by the `main -> main` output) → *then*, in a later turn, add the
   `CLAUDE.md` "push after landing gated work by default" instruction for future sessions.
   Nothing failed silently; the friction work's push completed independently of that note.

If you're still not seeing `921918b`/`95d2037` on a fresh `git log` after this, that'd
point to a sync lag on the mount rather than a missing-commit problem — worth a `git
fetch -v` timestamp check rather than re-deriving anything.
