"""sim/arc_pipeline.py — the Godot<->Collider contract.

The Godot shell NEVER computes physics (architecture invariant). Instead it
writes a request JSON, invokes this script, and reads the JSON/GLB artifacts
it produces. Everything lands in the request's out_dir (the shell uses the
gitignored runtime/ dir — derived from locally-loaded designs, never shipped).

Request schema:
{
  "mode": "setup" | "preview" | "solo" | "match",
  "tops": {"P1": "<combo folder or props json>", "P2": "..."},   # explicit, BYO
  "launches": [
     {"player": "P1", "t": 0.0, "x": -40, "y": 15, "aim_deg": -12,
      "power_mm_s": 140, "spin_rpm": 3000, "spin_dir": 1.0,
      "lean_deg": 0.0, "lean_az_deg": 0.0}
  ],
  "t_max": 300.0,
  "arena_shape": "bowl" | "box"   # optional, default "bowl" — see below
}

Modes:
  setup   -> per top: props_<P>.json, stats_<P>.json, top_<P>.glb
  preview -> solo sim of ONE player's launch -> preview_<P>.json  (the player's
             own trajectory line during aiming; the opponent never appears —
             except the CPU's locked-in line, which the shell shows on purpose)
  solo    -> full-length single-body run (no opponent) -> solo.json (terminal
             result — ended/unresolved, cause, t_end — + a telemetry summary +
             the trajectory; the standalone "launch one top and watch it play
             out" mode)
  match   -> full battle from the launch log -> match.json (result + trajectory
             + collision events)
  catalog -> {"corpus": <folder>} scan a local corpus into the visual builder's
             alphabetical part catalog + per-part thumbnail PNGs (builder.py)
  build   -> {"player", "name", "blade", "ratchet", "bit"} assemble a combo
             folder from catalog parts, then produce that player's setup
             artifacts; incompatible pairings fail loudly (ok: false)
  cpu_pick-> {"player", "seed"} seeded deterministic CPU combo + launch
             (builder.cpu_build) -> cpu_<P>.json + that player's setup artifacts
  convert -> {"corpus": <folder>[, "scale", "y_up"]} batch-normalize a raw
             category-pool drop (Blade/Ratchet/Bit dirs of .obj exports) into
             ready-to-simulate STL under <corpus>/_normalized; returns the STL
             root to hand straight to a catalog scan. Idempotent (skips already-
             converted categories). No physics.

Launch attitude (2026-08-05): "lean_deg" is how far the top's spin axis sits
off the WORLD vertical as it leaves the launcher, "lean_az_deg" the world
azimuth it tips toward (0 = +x, 90 = +y, same convention as every other angle
here). Both optional, both default 0.0 = the perfectly-upright launch that was
the only possibility before they existed. Passed through verbatim to
battle.Body — no conversion, unlike aim_deg/power_mm_s.

arena_shape: "bowl" (default) is the circular sloped dish. "box" is a flat
rectangular floor with vertical walls (BOX_HALF_X_MM/BOX_HALF_Y_MM/
BOX_OUT_MARGIN_MM in params.py, tunable via the settings panel) — supported for
"preview"/"solo" only. "match" rejects "box" loudly: match.py's decide_result
assumes a circular ring-out boundary and is called directly with bare scalars
by score_match.py's gated self-tests, so it can't be made shape-generic without
risking the Unit-3 gate (see docs/box-stadium-acceptance-criteria.md).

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


def _setup_player(player, path, out_dir, match_mod, stats_mod):
    """One player's setup artifacts: props_<P>.json, stats_<P>.json, top_<P>.glb."""
    from precompute import export_glb
    props = match_mod.load_top(path)  # loud BYO contract
    with open(os.path.join(out_dir, f"props_{player}.json"), "w") as f:
        json.dump(props, f)
    block = stats_mod.compute_stats(props)
    with open(os.path.join(out_dir, f"stats_{player}.json"), "w") as f:
        json.dump(block, f, indent=2, sort_keys=True)
    if os.path.isdir(os.path.expanduser(str(path))):
        export_glb(os.path.expanduser(str(path)),
                   os.path.join(out_dir, f"top_{player}.glb"))


def _safe_name(raw, fallback):
    keep = "".join(c for c in str(raw or "") if c.isalnum() or c in "_- ")
    return keep.strip().replace(" ", "_") or fallback


def run(request, out_dir):
    match_mod = _load("match")
    battle = _load("battle")
    stats_mod = _load("stats")
    params = match_mod.load_params(os.path.join(SIM_DIR, "params.py"))

    # Physics tuning overlay (settings panel / shared configs): a request may
    # carry {"tuning": {PARAM: value}} and/or {"tuning_file": path} — file
    # first, inline values win. Applied to the loaded params module only;
    # params.py itself never changes. These overlays are PERSISTED user data
    # (the panel's autosaved _active.json, shared config files) that legitimately
    # drift when a dial is retired — so drop_unknown=True skips unknown/retired
    # names with a warning rather than bricking the game on launch. Bad *values*
    # still fail loudly; direct callers of apply_tuning keep the strict default.
    tuning_mod = _load("tuning")
    overrides = {}
    if request.get("tuning_file"):
        overrides.update(tuning_mod.load_tuning_file(request["tuning_file"]))
    overrides.update(request.get("tuning") or {})
    applied = tuning_mod.apply_tuning(params, overrides, drop_unknown=True)

    mode = request.get("mode")
    tops = request.get("tops", {})

    # Arena shape: a request-level arena selection, not a tuning override (see
    # params.py's STADIUM_SHAPE comment — the tuning surface is float-only).
    # Defaults to "bowl" (zero behavior change unless explicitly requested).
    # Box shape is only correct for single-body modes: match.py's decide_result
    # is called with bare scalars by score_match.py's gated self-tests and its
    # own ring-out recomputation assumes a circular boundary, so a box-shape
    # 1v1 match would silently end early — reject it loudly instead.
    arena_shape = request.get("arena_shape", "bowl")
    if arena_shape not in ("bowl", "box"):
        raise ValueError(f"unknown arena_shape {arena_shape!r} (expected 'bowl' or 'box')")
    if mode == "match" and arena_shape == "box":
        raise ValueError("box stadium isn't supported for 1v1 matches yet "
                         "(solo/preview only) — leave arena_shape unset for match mode")
    params.STADIUM_SHAPE = arena_shape

    if mode == "tuning_spec":
        path = os.path.join(out_dir, "tuning_spec.json")
        tuning_mod.write_spec(path, params_mod=match_mod.load_params(
            os.path.join(SIM_DIR, "params.py")))
        return {"artifacts": ["tuning_spec.json"]}

    if mode == "setup":
        if not tops:
            raise match_mod.LoadError("setup request names no tops")
        for player, path in tops.items():
            _setup_player(player, path, out_dir, match_mod, stats_mod)
        return {"artifacts": sorted(os.listdir(out_dir))}

    if mode == "catalog":
        builder = _load("builder")
        cat = builder.build_catalog(request.get("corpus"),
                                    rescan=bool(request.get("rescan", False)))
        return {"artifacts": [os.path.basename(builder.BUILDER_CATALOG_PATH)],
                "counts": {k: len(cat[k]) for k in ("blades", "ratchets", "bits")}}

    if mode == "convert":
        combo_mod = _load("combo")
        corpus = request.get("corpus")
        if not corpus or not os.path.isdir(corpus):
            raise ValueError("convert request needs 'corpus': a raw pool folder")
        stl_root = combo_mod._ensure_stl_pool(
            corpus, scale=float(request.get("scale", 100.0)),
            y_up=bool(request.get("y_up", True)))
        return {"artifacts": [], "stl_root": stl_root,
                "converted": os.path.abspath(stl_root) != os.path.abspath(corpus)}

    if mode == "build":
        combo_mod = _load("combo")
        player = str(request.get("player", "P1"))
        name = _safe_name(request.get("name"), f"Custom_{player}")
        combo_dir = combo_mod.build_combo(
            request.get("blade"), request.get("bit"), name,
            os.path.join(out_dir, "combos"),
            ratchet_src=request.get("ratchet"), verbose=False)
        _setup_player(player, combo_dir, out_dir, match_mod, stats_mod)
        made = [f"props_{player}.json", f"stats_{player}.json", f"top_{player}.glb"]
        return {"artifacts": [f for f in made
                              if os.path.exists(os.path.join(out_dir, f))],
                "combo_dir": combo_dir}

    if mode == "card":
        # analysis card for a part (.stl) or combo folder — local files only
        rc = _load("render_card")
        src = request.get("path")
        if not src:
            raise ValueError("card request needs 'path': a combo folder or one .stl")
        base = os.path.basename(os.path.normpath(src))
        if base.lower().endswith(".stl"):
            base = os.path.splitext(base)[0]
        out_png, card = rc.render_card(src, out_png=os.path.join(
            out_dir, f"card_{_safe_name(base, 'design')}.png"))
        card_json = os.path.splitext(out_png)[0] + ".json"
        with open(card_json, "w") as f:
            json.dump(card, f, indent=2, sort_keys=True)
        return {"artifacts": [os.path.basename(out_png),
                              os.path.basename(card_json)],
                "card": {k: card[k] for k in ("name", "type", "type_scores",
                                              "stats", "warnings")}}

    if mode == "cpu_pick":
        builder = _load("builder")
        player = str(request.get("player", "P2"))
        spec_ = builder.cpu_build(builder.load_builder_catalog(),
                                  int(request.get("seed", 0)),
                                  os.path.join(out_dir, "combos"), player=player)
        _setup_player(player, spec_["combo_dir"], out_dir, match_mod, stats_mod)
        cpu_json = os.path.join(out_dir, f"cpu_{player}.json")
        with open(cpu_json, "w") as f:
            json.dump(spec_, f, indent=2)
        return {"artifacts": [os.path.basename(cpu_json)], "cpu": spec_}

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
        return {"artifacts": [os.path.basename(out)], "tuning": applied}

    if mode == "solo":
        launches = [launch_to_velocity(l) for l in request.get("launches", [])]
        if len(launches) != 1:
            raise ValueError("solo mode takes exactly one launch — no opponent")
        player = launches[0]["player"]
        props = match_mod.load_top(tops.get(player))
        stream_path = os.path.join(out_dir, "stream_solo.jsonl")
        if os.path.exists(stream_path):
            os.remove(stream_path)
        traj = battle.simulate_battle(
            [{"id": player, "props": props, "launch": launches[0]}],
            params, t_max=float(request.get("t_max", 300.0)),
            stream_path=stream_path)
        result = match_mod.decide_solo_result(traj, player)
        telemetry_mod = _load("telemetry")
        tell = telemetry_mod.analyze_body(
            player, [s for s in traj["steps"] if s["body_id"] == player],
            traj["arena"], traj["dt"], telemetry_mod.PARK_SPEED_DEFAULT)
        tell.pop("_series", None)
        out = os.path.join(out_dir, "solo.json")
        with open(out, "w") as f:
            json.dump({"result": result, "telemetry": tell, "trajectory": traj,
                      "tops": {player: props.get("name", player)}}, f)
        return {"artifacts": ["solo.json"], "result": result, "tuning": applied}

    if mode == "match":
        spec_ = {
            "seed": int(request.get("seed", 0)),
            "t_max": float(request.get("t_max", 300.0)),
            "launches": [launch_to_velocity(l) for l in request.get("launches", [])],
        }
        stream_path = os.path.join(out_dir, "stream_match.jsonl")
        if os.path.exists(stream_path):
            os.remove(stream_path)
        m = match_mod.run_match({p: tops.get(p) for p in tops}, spec_, params,
                                stream_path=stream_path)
        out = os.path.join(out_dir, "match.json")
        with open(out, "w") as f:
            json.dump(m, f)
        return {"artifacts": ["match.json"], "result": m["result"],
                "tuning": applied}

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
