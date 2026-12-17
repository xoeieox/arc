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

# the game (Godot 4.3+): hot-seat 1v1 or Battle-the-CPU — build a combo in
# the visual part picker (or load a folder), watch your trajectory replot
# live as you tweak the launch, then a deterministic battle with slow-mo,
# free camera, collision framing (N/P), and replays. The CPU locks in first
# and its path is shown — you aim against it.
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
| `sim/score_drive.py` | bit-tip drive: spin converts to sustained travel by tip shape |
| `sim/score_wall.py` | wall recoil: inelastic rim strikes that scrub spin |
| `sim/score_stadium.py` | stadium physics: emergent orbits/spiral-in on a real sloped dish |
| `sim/score_builder.py` | visual builder catalog + deterministic CPU pick + live-preview latency |

## Custom combos

`sim/combo.py` builds mix-and-match combos from a local parts corpus
(interchangeable bits + blade sets that share the standard frame):

```bash
.venv/bin/python sim/combo.py scan
.venv/bin/python sim/combo.py list --bits
.venv/bin/python sim/combo.py build --blade <design> --bit <bit.stl> --name MyCombo
```

Built combos are ordinary folders — point the game's folder picker at them.

## Take it and run with it

If you want to take this and do it up - fork it, fold it into your own tool,
ship a version of your own - please do. That is the whole point of it being
public. MIT-licensed; attribution welcome, never required.
