"""sim/arc_pipeline.py — the Godot<->Collider contract.

The Godot shell NEVER computes physics (architecture invariant). Instead it
writes a request JSON, invokes this script, and reads the JSON/GLB artifacts
it produces. Everything lands in the request's out_dir (the shell uses the
gitignored runtime/ dir — derived from locally-loaded designs, never shipped).

Request schema:
{
  "mode": "setup" | "preview" | "match",
  "tops": {"P1": "<combo folder or props json>", "P2": "..."},   # explicit, BYO
  "launches": [
     {"player": "P1", "t": 0.0, "x": -40, "y": 15, "aim_deg": -12,
      "power_mm_s": 140, "spin_rpm": 3000, "spin_dir": 1.0}
  ],
  "t_max": 300.0
}

Modes:
  setup   -> per top: props_<P>.json, stats_<P>.json, top_<P>.glb
  preview -> solo sim of ONE player's launch -> preview_<P>.json  (the player's
             own trajectory line during aiming; the opponent never appears)
  match   -> full battle from the launch log -> match.json (result + trajectory
             + collision events)

Always writes status.json {"ok": true/false, "error": ...} last, so the shell
has a single completion signal. Exit 0 iff ok.

Usage:
    python sim/arc_pipeline.py <request.json> <out_dir>
"""
import sys
import os
import json
import math
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def launch_to_velocity(launch):
    """aim_deg/power_mm_s -> vx,vy (physics-side conversion, not the shell's)."""
    if "vx" in launch or "vy" in launch:
        return dict(launch)
    aim = math.radians(float(launch.get("aim_deg", 0.0)))
    power = float(launch.get("power_mm_s", 120.0))
    out = dict(launch)
    out["vx"] = power * math.cos(aim)
    out["vy"] = power * math.sin(aim)
    return out


def run(request, out_dir):
    match_mod = _load("match")
    battle = _load("battle")
    stats_mod = _load("stats")
    params = match_mod.load_params(os.path.join(SIM_DIR, "params.py"))

    mode = request.get("mode")
    tops = request.get("tops", {})

    if mode == "setup":
        if not tops:
            raise match_mod.LoadError("setup request names no tops")
        from precompute import export_glb
        for player, path in tops.items():
            props = match_mod.load_top(path)  # loud BYO contract
            with open(os.path.join(out_dir, f"props_{player}.json"), "w") as f:
                json.dump(props, f)
            block = stats_mod.compute_stats(props)
            with open(os.path.join(out_dir, f"stats_{player}.json"), "w") as f:
                json.dump(block, f, indent=2, sort_keys=True)
            if os.path.isdir(os.path.expanduser(str(path))):
                export_glb(os.path.expanduser(str(path)),
                           os.path.join(out_dir, f"top_{player}.glb"))
        return {"artifacts": sorted(os.listdir(out_dir))}

    if mode == "preview":
        launches = [launch_to_velocity(l) for l in request.get("launches", [])]
        if len(launches) != 1:
            raise ValueError("preview mode takes exactly one launch (your own top; "
                             "the opponent's line is never shown)")
        player = launches[0]["player"]
        props = match_mod.load_top(tops.get(player))
        traj = battle.simulate_battle(
            [{"id": player, "props": props, "launch": launches[0]}],
            params, t_max=float(request.get("t_max", 30.0)))
        out = os.path.join(out_dir, f"preview_{player}.json")
        with open(out, "w") as f:
            json.dump(traj, f)
        return {"artifacts": [os.path.basename(out)]}

    if mode == "match":
        spec_ = {
            "seed": int(request.get("seed", 0)),
            "t_max": float(request.get("t_max", 300.0)),
            "launches": [launch_to_velocity(l) for l in request.get("launches", [])],
        }
        m = match_mod.run_match({p: tops.get(p) for p in tops}, spec_, params)
        out = os.path.join(out_dir, "match.json")
        with open(out, "w") as f:
            json.dump(m, f)
        return {"artifacts": ["match.json"], "result": m["result"]}

    raise ValueError(f"unknown mode {mode!r}")


def main():
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        sys.exit(1)
    req_path, out_dir = sys.argv[1], sys.argv[2]
    os.makedirs(out_dir, exist_ok=True)
    status = {"ok": False, "error": None}
    try:
        with open(req_path) as f:
            request = json.load(f)
        info = run(request, out_dir)
        status.update({"ok": True, **info})
    except Exception as e:
        status["error"] = f"{type(e).__name__}: {e}"
    finally:
        with open(os.path.join(out_dir, "status.json"), "w") as f:
            json.dump(status, f, indent=2)
    if not status["ok"]:
        print(f"ERROR: {status['error']}", file=sys.stderr)
        sys.exit(1)
    print(json.dumps(status))


if __name__ == "__main__":
    main()
