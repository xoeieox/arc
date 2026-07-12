# Streaming Battle Playback — Acceptance Criteria

Gate: `sim/score_stream.py` (exit 0 iff all five criteria pass, plus a
concurrency self-test that exits loudly on any corrupted stream line).
Mirrors `docs/solo-mode-acceptance-criteria.md`'s format and rigor for a
smaller, non-Unit feature.

## What this is

Match and solo runs compute their entire trajectory (up to ~15,000 output
steps) in one in-memory pass before anything reaches disk — at high RPM this
is a 30-60s wall-clock wait behind a blocking overlay (see the RPM-ceiling
numbers in the root `CLAUDE.md`). This feature lets `battle.py`'s
`simulate_battle` optionally stream the trajectory to disk as it computes it,
so Godot can start rendering the battle while Python is still simulating it —
a growing timeline instead of wait-then-play.

## The model

`simulate_battle(..., stream_path=None, stream_interval_s=STREAM_INTERVAL_S)`
gets two new trailing, fully-backward-compatible keyword arguments. When
`stream_path` is set, an NDJSON (newline-delimited JSON) file is written
alongside the existing in-memory `steps`/`events`/`wall_strikes`
accumulation:

```
{"kind": "stream_header", "t_start": ..., "dt": ..., "arena": {...}}
{"kind": "batch", "steps": [...since last flush...], "collisions": [...], "wall_strikes": [...]}
... (one "batch" line per flush, at most every stream_interval_s wall-clock seconds) ...
{"kind": "done"}
```

Batch-per-flush (not per-step) keeps line count bounded by flush count
(dozens per match), not step count (thousands) — cheap to write and to tail.
The flush check lives at output-step granularity (once per `DT=0.02s` of sim
time), never inside the contact-gated substep loop (which produces no new
output steps, just finer integration). `STREAM_INTERVAL_S` (default `1.0`) is
a plain module constant in `battle.py`, not a `params.py`/tuning-surface
value — like `DT`/`DT_SUB`, it's a solver/engineering knob with zero effect on
physics output, not a "feel" dial a player or designer would tune.

`match.py`'s `run_match` and `arc_pipeline.py`'s `"match"`/`"solo"` mode
handlers thread `stream_path` straight through to
`stream_match.jsonl`/`stream_solo.jsonl` in the request's `out_dir`, deleting
any stale file first. `"preview"` mode is untouched (already ~0.15s
round-trip). The two-body match *result* (`decide_result`, simultaneous-death
tie-break) still requires the complete trajectory — unchanged; streaming only
affects when the battle *animation* becomes visible, not when the result is
decided.

A bad/unwritable `stream_path` degrades to no streaming (one `stderr`
warning) rather than crashing the simulation — the streaming write is a pure
side effect, never load-bearing for the returned trajectory.

## Criteria

1. **Incremental growth** — the stream file's size strictly grows over
   wall-clock time *during* a run (observed via a background-thread
   simulation + main-thread polling), not just once at the very end. This is
   the actual point of the feature and must be gated, not eyeballed.
2. **Content parity** — concatenating every `"batch"` line's
   `steps`/`collisions`/`wall_strikes` reconstructs byte-for-byte the same
   content as an authoritative, non-streamed run with identical inputs (the
   physics engine is fully deterministic, so this must hold exactly).
3. **Default no-op** — `stream_path=None` (the default, omittable entirely)
   produces a byte-identical return dict and writes zero new files,
   protecting all 14 pre-existing `simulate_battle`/`run_match` call sites.
4. **Graceful degradation** — an unwritable/nonexistent `stream_path`
   directory does not raise; the simulation still returns the correct,
   complete trajectory.
5. **Pipeline integration** — both `"match"` and `"solo"` modes produce a
   well-formed stream file ending in `{"kind": "done"}`, and re-running the
   same request into the same `out_dir` doesn't leave stale/doubled content
   (proves the delete-before-run guard end-to-end).

Plus a **concurrency self-test**: a background thread runs a real
collision-heavy two-body simulation while the main thread repeatedly reads
the stream file mid-write; every complete (`\n`-terminated) line must parse
as valid JSON at every sampled instant — the anti-corruption guarantee that
makes it safe for a separate process (Godot) to tail the file live.

## Godot-side consumption (not gated here — headless can't render)

`PipelineClient.gd` tails `stream_<mode>.jsonl` by byte offset (never
re-reading the whole growing file), buffers any trailing partial line, and
emits a `progress` signal carrying only each poll's new records.
`Playback.gd` grows incrementally via `append_steps` (not a full
`load_trajectory` re-index) and exposes a `live` follow-mode that snaps to
the latest available sample instead of free-scrubbing. `Main.gd` transitions
out of the blocking busy overlay into a live battle view once a small buffer
of simulated time has accumulated, and always performs the existing full
authoritative `match.json`/`solo.json` load on `pipeline.finished` — which
guarantees correctness regardless of any streaming quirks. See the Godot
autopilot smoke tests for regression coverage of this path; the actual
visible "growing timeline" effect needs a human/non-headless check.
