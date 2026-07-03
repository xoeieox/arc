# Arc

A 3D battling-tops game driven by **Collider**, an open-source headless physics
engine. Python computes all physics; Godot 4 renders trajectories and collects
input. The trajectory file is the entire contract between them.

Arc ships with **zero bundled top designs** — you bring your own combo folder
of STL parts (parts share one CAD origin; `metal`/`steel` in a filename means
steel, everything else prints as plastic).

## Quickstart

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt

# Collider, headless — analyze a design and run the Unit 1 feel gate
.venv/bin/python sim/run_all.py <your-combo-folder>

# a full 1v1 match, headless
.venv/bin/python sim/match.py --top P1=<folder-a> --top P2=<folder-b>

# derived stats (every number read from geometry — nothing is authored)
.venv/bin/python sim/stats.py <folder>

# the game (Godot 4.3+): hot-seat 1v1 — hidden setup with your own
# trajectory preview, then a deterministic battle with slow-mo, free
# camera, collision framing (N/P), and replays
godot --path godot
```

## Acceptance gates

Every unit has an objective, anti-gameable, headless gate — all currently PASS:

| gate | scope |
|---|---|
| `sim/score.py` | Unit 1: single top feels real (orbit, decay, topple, I_spin, COM) |
| `sim/score_collision.py` | Unit 2: contour contact, momentum sanity, spin-steal, mass asymmetry |
| `sim/score_match.py` | Unit 3: ring-out/sleep-out, terminal mapping, replay determinism, BYO loading |
| `sim/score_stats.py` | Unit 4: every displayed stat traceable to geometry |

## Custom combos

`sim/combo.py` builds mix-and-match combos from a local parts corpus
(interchangeable bits + blade sets that share the standard frame):

```bash
.venv/bin/python sim/combo.py scan
.venv/bin/python sim/combo.py list --bits
.venv/bin/python sim/combo.py build --blade <design> --bit <bit.stl> --name MyCombo
```

Built combos are ordinary folders — point the game's folder picker at them.
