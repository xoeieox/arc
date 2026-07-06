"""sim/builder.py — Collider side of the visual combo builder + CPU opponent.

Three headless jobs (the Godot shell renders; every number and file here is
computed in Python, per the architecture invariant):

  1. build_catalog(corpus_root) — flatten combo.py's scanned part catalog into
     the builder's shape: three flat, case-insensitively ALPHABETICAL layers
     (blades / ratchets / bits), each entry carrying its source path(s) and a
     thumbnail PNG. Written to runtime/builder_catalog.json.
  2. ensure_thumbnail(...) — render one PNG per part: an orthographic
     painter's-algorithm plot (matplotlib Agg, no GL), part colors matching
     the GLB export's material colors so the grid matches the 3D scene.
     Cached in runtime/thumbs/ keyed by source path, refreshed on mtime.
  3. cpu_build(catalog, seed, ...) — the dumb (non-learning) CPU opponent:
     a seeded, deterministic scripted chooser. Picks one blade+ratchet+bit
     and launch parameters inside the documented CPU_LAUNCH_RANGES, retrying
     deterministically when a pairing fails assembly validation ("some
     pairings are impossible" is corpus-truth, not an error). No opponent
     modeling, no adaptation — out of scope by design.

Everything here reads the user's locally-loaded corpus at runtime and writes
gitignored runtime/ artifacts; nothing ships (zero-bundled-designs invariant).
"""
import os
import sys
import json
import math
import random
import hashlib

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

BUILDER_CATALOG_PATH = os.path.join(REPO, "runtime", "builder_catalog.json")
THUMBS_DIR = os.path.join(REPO, "runtime", "thumbs")
STANDARD_RATCHET_NAME = "Standard (generated)"

# The CPU's launch-parameter space. Mirrors the human setup sliders in
# godot/scripts/Main.gd (same units, slightly conservative ends so the CPU
# never launches at a degenerate extreme). Documented here because the gate
# asserts picks stay inside these ranges.
CPU_LAUNCH_RANGES = {
    "angle_deg": (-180.0, 180.0),   # position around the rim
    "aim_off_deg": (-60.0, 60.0),   # aim relative to straight-inward
    "power_mm_s": (100.0, 220.0),
    "spin_rpm": (5000.0, 14000.0),
}
CPU_SPAWN_R = 90.0  # rim launch radius, same constant the shell uses


def _load(name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _thumb_path(key):
    return os.path.join(THUMBS_DIR, hashlib.sha256(key.encode()).hexdigest()[:16] + ".png")


def _part_color(fname):
    """The same material->color mapping precompute.export_glb uses, so a part
    looks the same in the picker grid and in the assembled 3D scene."""
    import colorsys
    from analyze import infer_material
    if infer_material(fname) == "steel":
        return (0.83, 0.85, 0.88)
    hue = int(hashlib.sha256(fname.lower().encode()).hexdigest(), 16) % 360 / 360.0
    return colorsys.hsv_to_rgb(hue, 0.55, 0.85)


def _render_thumb(stl_paths, out_png, view="top", px=256, max_faces=40000):
    """Orthographic painter's-algorithm render of one part (or a blade set's
    parts together): depth-sort the triangles, shade by normal, draw as a
    PolyCollection. No GL/offscreen context needed, so it works headless on
    any machine that can run the analyzer."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from analyze import load_mesh

    if view == "side":            # bits read best in profile (tip shape)
        axes2d, toward = (0, 2), np.array([0.0, -1.0, 0.0])
    else:                         # blades/ratchets read best top-down
        axes2d, toward = (0, 1), np.array([0.0, 0.0, 1.0])
    key_light = np.array([0.45, 0.35, 0.82])
    key_light /= np.linalg.norm(key_light)

    fig = plt.figure(figsize=(px / 100.0, px / 100.0), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    bg = "#191b21"  # matches the shell's panel color
    fig.patch.set_facecolor(bg)
    ax.set_facecolor(bg)
    ax.set_axis_off()
    ax.set_aspect("equal")

    lo = np.array([np.inf, np.inf])
    hi = np.array([-np.inf, -np.inf])
    drew_any = False
    for path in stl_paths:
        mesh = load_mesh(path)
        if mesh is None:
            continue
        v, f = mesh.vertices, mesh.faces
        if len(f) == 0:
            continue
        depth = (v @ toward)[f].mean(axis=1)
        normals = mesh.face_normals
        if len(f) > max_faces:  # thin tiny faces: invisible at 256px anyway
            areas = mesh.area_faces
            keep = np.argsort(areas)[-max_faces:]
            f, depth, normals = f[keep], depth[keep], normals[keep]
        order = np.argsort(depth)
        tris = v[:, axes2d][f[order]]
        n = normals[order]
        lam = np.clip(n @ toward, 0.0, 1.0)
        key = np.clip(n @ key_light, 0.0, 1.0)
        shade = (0.30 + 0.50 * lam + 0.20 * key)[:, None]
        base = np.array(_part_color(os.path.basename(path)))[None, :]
        cols = np.clip(base * shade, 0.0, 1.0)
        ax.add_collection(PolyCollection(
            tris, facecolors=cols, edgecolors="none", antialiaseds=False))
        lo = np.minimum(lo, tris.reshape(-1, 2).min(axis=0))
        hi = np.maximum(hi, tris.reshape(-1, 2).max(axis=0))
        drew_any = True
    if not drew_any:
        plt.close(fig)
        raise ValueError(f"no renderable geometry in {stl_paths}")
    span = float(max(hi - lo)) or 1.0
    mid = (lo + hi) / 2.0
    pad = 0.55 * span * 1.08
    ax.set_xlim(mid[0] - pad, mid[0] + pad)
    ax.set_ylim(mid[1] - pad, mid[1] + pad)
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    fig.savefig(out_png, facecolor=bg)
    plt.close(fig)
    return out_png


def ensure_thumbnail(stl_paths, key, view="top", thumbs_dir=None):
    """Render (or reuse) the cached thumbnail for a part. Cache key is the
    part's identity; staleness is by source mtime."""
    out = os.path.join(thumbs_dir or THUMBS_DIR,
                       hashlib.sha256(key.encode()).hexdigest()[:16] + ".png")
    try:
        if os.path.exists(out):
            src_mtime = max(os.path.getmtime(p) for p in stl_paths)
            if os.path.getmtime(out) >= src_mtime:
                return out
        return _render_thumb(stl_paths, out, view=view)
    except Exception as e:
        print(f"  thumbnail failed for {key}: {e}", file=sys.stderr)
        return None


def _standard_ratchet_stl():
    """Materialize the generated STANDARD ratchet (original procedural
    geometry, see combo.make_standard_ratchet) so it can be thumbnailed and
    offered as an always-available middle-layer choice."""
    combo = _load("combo")
    out = os.path.join(REPO, "runtime", "standard_ratchet.stl")
    if not os.path.exists(out):
        os.makedirs(os.path.dirname(out), exist_ok=True)
        combo.make_standard_ratchet(out)
    return out


def build_catalog(corpus_root, rescan=False, thumbs=True,
                  out_path=None, thumbs_dir=None, scan_cache=None):
    """corpus scan -> flat alphabetical builder catalog (+ thumbnails).

    Reuses runtime/part_catalog.json when it already covers this corpus
    (scanning reloads every bit/ratchet mesh — expensive on a shared volume);
    pass rescan=True to force. Writes the builder catalog JSON (default
    BUILDER_CATALOG_PATH) and returns it. out_path/thumbs_dir/scan_cache
    override the runtime/ locations — used by the gate so scoring never
    touches the player's real catalog."""
    combo = _load("combo")
    out_path = out_path or BUILDER_CATALOG_PATH
    thumbs_dir = thumbs_dir or THUMBS_DIR
    if scan_cache:
        combo.CATALOG_PATH = scan_cache
    corpus_root = os.path.abspath(os.path.expanduser(corpus_root))
    if not os.path.isdir(corpus_root):
        raise ValueError(f"corpus root does not exist: {corpus_root}")

    cat = None
    if not rescan and os.path.exists(combo.CATALOG_PATH):
        with open(combo.CATALOG_PATH) as f:
            prior = json.load(f)
        if os.path.abspath(prior.get("corpus", "")) == corpus_root:
            cat = prior
    if cat is None:
        cat = combo.scan(corpus_root)

    def thumb(paths, cache_key, view):
        return ensure_thumbnail(paths, cache_key, view, thumbs_dir) if thumbs else None

    # scan-time paths may be relative (CLI runs from the repo root); the
    # catalog's consumers (Godot-spawned pipeline processes) run from an
    # arbitrary cwd, so bake in absolute paths
    blades, ratchets, bits = [], [], []
    for d in cat["designs"]:
        for i, b in enumerate(d["blades"]):
            name = d["name"] if len(d["blades"]) == 1 else f"{d['name']} (set {i + 1})"
            folder = os.path.abspath(b["folder"])
            parts = [os.path.join(folder, p) for p in b["parts"]]
            blades.append({"name": name, "folder": folder, "parts": b["parts"],
                           "thumb": thumb(parts, folder, "top")})
        for r in d.get("ratchets", []):
            files = [os.path.abspath(p) for p in (r.get("files") or [r["file"]])]
            name = r.get("name") or os.path.splitext(os.path.basename(files[0]))[0]
            ratchets.append({"name": name, "file": files[0],
                             "files": files if len(files) > 1 else None,
                             "thumb": thumb(files, files[0], "top")})
        for b in d["bits"]:
            files = [os.path.abspath(p) for p in (b.get("files") or [b["file"]])]
            name = b.get("name") or os.path.splitext(os.path.basename(files[0]))[0]
            bits.append({"name": name, "file": files[0], "tip": b.get("tip", ""),
                        "thumb": thumb(files, files[0], "side")})

    # the generated standard ratchet is always on offer (original geometry;
    # "file": None tells the build step to use the default insertion path)
    std = _standard_ratchet_stl()
    ratchets.append({"name": STANDARD_RATCHET_NAME, "file": None,
                     "thumb": thumb([std], "standard-ratchet", "top")})

    key = lambda e: e["name"].casefold()
    out = {"corpus": corpus_root,
           "blades": sorted(blades, key=key),
           "ratchets": sorted(ratchets, key=key),
           "bits": sorted(bits, key=key)}
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        json.dump(out, f, indent=2)
    return out


def load_builder_catalog():
    if not os.path.exists(BUILDER_CATALOG_PATH):
        raise ValueError("no builder catalog yet — run the catalog step against "
                         "a local corpus first (the shell's 'choose corpus' flow)")
    with open(BUILDER_CATALOG_PATH) as f:
        return json.load(f)


# --------------------------------------------------------------------------
# CPU opponent — seeded scripted chooser, deterministic end to end
# --------------------------------------------------------------------------
def cpu_launch(rng, player="P2"):
    """Launch parameters inside CPU_LAUNCH_RANGES. Aim is expressed relative
    to straight-inward from the rim spot, so every pick heads into the dish."""
    a_lo, a_hi = CPU_LAUNCH_RANGES["angle_deg"]
    o_lo, o_hi = CPU_LAUNCH_RANGES["aim_off_deg"]
    p_lo, p_hi = CPU_LAUNCH_RANGES["power_mm_s"]
    s_lo, s_hi = CPU_LAUNCH_RANGES["spin_rpm"]
    angle = rng.uniform(a_lo, a_hi)
    inward = angle + 180.0  # from rim position toward the center
    aim = (inward + rng.uniform(o_lo, o_hi) + 180.0) % 360.0 - 180.0
    ang_rad = math.radians(angle)
    return {
        "player": player, "t": 0.0,
        "x": CPU_SPAWN_R * math.cos(ang_rad),
        "y": CPU_SPAWN_R * math.sin(ang_rad),
        "angle_deg": round(angle, 2),
        "aim_deg": round(aim, 2),
        "power_mm_s": round(rng.uniform(p_lo, p_hi), 1),
        "spin_rpm": round(rng.uniform(s_lo, s_hi), 0),
        "spin_dir": 1.0,
    }


def cpu_build(catalog, seed, out_root, player="P2", max_attempts=10):
    """Deterministically pick and assemble the CPU's combo. Same seed + same
    catalog -> the identical combo folder and launch dict, every time (replay
    guarantee). Incompatible picks are retried with the same rng stream, so
    determinism survives corpus quirks. Returns the cpu spec dict."""
    combo = _load("combo")
    if not catalog["blades"] or not catalog["bits"]:
        raise ValueError("CPU needs at least one blade and one bit in the "
                         "builder catalog — load a corpus with both")
    rng = random.Random(int(seed))
    errors = []
    for attempt in range(1, max_attempts + 1):
        blade = rng.choice(catalog["blades"])
        ratchet = rng.choice(catalog["ratchets"]) if catalog["ratchets"] else {"file": None}
        bit = rng.choice(catalog["bits"])
        try:
            combo_dir = combo.build_combo(
                blade["folder"], bit["file"], "CPU", out_root,
                ratchet_src=ratchet.get("files") or ratchet.get("file"), verbose=False)
        except Exception as e:
            errors.append(f"attempt {attempt}: {e}")
            continue
        launch = cpu_launch(rng, player=player)
        return {"player": player, "seed": int(seed), "attempts": attempt,
                "combo_dir": combo_dir,
                "parts": {"blade": blade["name"], "ratchet": ratchet.get("name", ""),
                          "bit": bit["name"]},
                "launch": launch}
    raise ValueError(f"CPU could not assemble a valid combo in {max_attempts} "
                     f"attempts (seed {seed}): " + " | ".join(errors[-3:]))
