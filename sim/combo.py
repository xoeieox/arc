"""sim/combo.py — component mix-and-match: build custom combos from the local
design corpus (dev-time, gitignored — nothing here ships, per the
zero-bundled-designs invariant).

The corpus convention this exploits (verified across the CrazyAries corpus):
every design keeps its parts in a shared CAD frame — blades XY-centered around
the spin axis spanning roughly z=[-3..14]mm, bits XY-centered with the tip
near z=0 and the shaft running up through the blade to z≈29.8. Because the
frames agree, a combo is a plain union of files: copy the chosen Blade parts
and the chosen Bit into one folder, no per-part alignment (CLAUDE.md
invariant). Designs that don't follow the convention (print-layout exports,
integrated one-piece combos) simply can't donate parts — the analyzer's
off-axis validation rejects bad assemblies loudly, which is the acceptable
"some pairings are impossible" outcome.

Usage:
    python sim/combo.py scan   [--corpus "Community Designs"]
    python sim/combo.py list   [--bits] [--blades] [--ratchets]
    python sim/combo.py build --blade <design-or-Blade-folder> --bit <bit .stl>
                              [--ratchet <ratchet .stl[,ratchet2.stl,...]>]
                              --name MyCombo [--out-root runtime/combos]

`scan --corpus <folder>` also accepts a raw category-pool corpus straight off
disk (e.g. a real "Beyblade X STL" drop: top-level Blade/Ratchet/Bit dirs of
hobbyist CAD exports) — if those dirs still hold .obj rather than .stl, scan
auto-normalizes them via sim/import_pool_corpus.py into <corpus>/_normalized
(mm units, Z spin axis) before cataloging, so pointing at the folder Dustin
hands you is enough; no separate manual conversion step. --pool-scale/
--pool-y-up tune that one-time conversion (defaults match the real corpus).

`build` output is a normal combo folder — the whole existing pipeline
(precompute, stats, GLB export, matches, the Godot folder picker) consumes it
with no special cases.

Every built combo gets a ratchet middle layer: pass --ratchet to use a real
part, or omit it and (when the blade set doesn't already contain one) a
generated STANDARD ratchet is dropped in — an original procedural 6-lobed
annulus (no third-party geometry, so it can ship), placed in the corpus's
native z-band and named so the render stacker seats it bit -> ratchet ->
blade. Same contract as tip defaults for a missing bit: documented default,
never silently nothing.
"""
import sys
import os
import re
import json
import shutil
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

CATALOG_PATH = os.path.join(REPO, "runtime", "part_catalog.json")

# Pooled-corpus assembly (2026-07-09). Community-Designs parts share one CAD
# frame (see module docstring), so a combo is a plain file union — no per-part
# alignment. A raw category-pool drop (Beyblade X: separate Blade/Ratchet/Bit
# folders) breaks that assumption: each category was exported in its OWN frame,
# so a mix-and-match blade can sit ~1780mm off in Z from the bit/ratchet. That
# is not a shared origin, and analyze.py's off-axis validation (correctly)
# rejects it. align_pool_stack detects this by the per-role min-Z spread and,
# only then, drops each role group onto the shared floor (tip near z=0,
# XY-centered on the spin axis) — the exact "each part tip-near-0" convention
# analyze.py already handles for Community combos and _assemble_render_offsets
# already reseats for the GLB. It is a strict no-op for already-shared-origin
# parts (spread <= threshold), so nothing existing regresses; it moves whole
# role GROUPS by one offset so a multi-part blade's internal geometry is
# preserved (never per-part registration). The engaged case is the ONE carve-out
# to CLAUDE.md's "no per-part alignment" rule and, because it bakes shared-origin
# STL to disk, the simulate/battle path still only ever sees shared-origin parts.
POOL_ZSPREAD_MM = 60.0


def _role_of(fname):
    """Stacking role from filename, matching scan_folder/export_glb detection."""
    low = fname.lower()
    if "bit" in low:
        return "bit"
    if "ratchet" in low:
        return "ratchet"
    return "blade"


def align_pool_stack(out_dir, verbose=False):
    """Bring a freshly-copied combo folder's parts into the shared-origin
    convention when they came from a mis-framed category pool (see
    POOL_ZSPREAD_MM). Groups the .stl files in out_dir by role, and if the
    per-role min-Z spread exceeds the threshold, translates each role group so
    its lowest point sits at z=0 and it is XY-centered on the spin axis, then
    rewrites the files in place. No-op (returns False) for shared-origin parts.

    Returns True iff any file was rewritten."""
    import trimesh
    import numpy as np

    files = sorted(f for f in os.listdir(out_dir) if f.lower().endswith(".stl"))
    groups = {}  # role -> list of (fname, mesh)
    for f in files:
        m = trimesh.load(os.path.join(out_dir, f), force="mesh")
        groups.setdefault(_role_of(f), []).append((f, m))
    if not groups:
        return False

    stats = {}  # role -> (min_z, xy_mean[2])
    for role, items in groups.items():
        v = np.concatenate([m.vertices for _, m in items])
        stats[role] = (float(v[:, 2].min()), v[:, :2].mean(axis=0))

    zmins = [s[0] for s in stats.values()]
    z_spread = max(zmins) - min(zmins)
    if z_spread <= POOL_ZSPREAD_MM:
        return False  # already shares a frame — do NOT touch the files

    for role, items in groups.items():
        zmin, xy = stats[role]
        off = np.array([-xy[0], -xy[1], -zmin])  # one offset for the whole group
        for f, m in items:
            m.apply_translation(off)
            m.export(os.path.join(out_dir, f))
    if verbose:
        print(f"pool-aligned: {z_spread:.0f}mm cross-frame gap collapsed onto the "
              f"shared floor ({len(files)} parts, {len(groups)} layers)")
    return True


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _stl_meta(path):
    import trimesh
    import numpy as np
    m = trimesh.load(path, force="mesh")
    v = m.vertices
    r = np.linalg.norm(v[:, :2], axis=1)
    com = m.center_mass
    return {
        "z_min": round(float(v[:, 2].min()), 2),
        "z_max": round(float(v[:, 2].max()), 2),
        "r_max": round(float(r.max()), 2),
        "xy_com_off": round(float(np.linalg.norm(com[:2])), 2),
        "volume_mm3": round(float(m.volume), 1),
    }


def _ensure_stl_pool(corpus_root, scale=100.0, y_up=True):
    """A raw pool corpus (e.g. the real "Beyblade X STL" drop) keeps its
    Blade/Ratchet/Bit dirs as hobbyist CAD exports (.obj, wrong unit scale,
    often Y-up) rather than ready-to-simulate STL. Auto-normalize such a
    corpus via sim/import_pool_corpus.py into <corpus_root>/_normalized
    (mm units, Z spin axis, material tags preserved) and return that dir;
    an already-STL corpus (or one with no top-level Blade/Ratchet/Bit at
    all, e.g. CrazyAries) passes through untouched. Idempotent: skips
    re-converting any category whose normalized output already exists, so
    repeat scans of an already-normalized corpus cost nothing."""
    cats = [c for c in ("Blade", "Ratchet", "Bit")
            if os.path.isdir(os.path.join(corpus_root, c))]
    if not cats:
        return corpus_root

    dest_root = os.path.join(corpus_root, "_normalized")
    needs_convert = {}
    for cat in cats:
        src = os.path.join(corpus_root, cat)
        files = [f for f in os.listdir(src) if not f.startswith(".")]
        if not any(f.lower().endswith(".obj") for f in files):
            continue  # already STL (or empty) — nothing to convert
        dest = os.path.join(dest_root, cat)
        if os.path.isdir(dest) and os.listdir(dest):
            continue  # already normalized from a prior scan
        needs_convert[cat] = src

    if not needs_convert:
        if os.path.isdir(dest_root) and any(
                os.path.isdir(os.path.join(dest_root, c)) for c in cats):
            return dest_root
        return corpus_root

    ipc = _load("import_pool_corpus")
    for cat, src in needs_convert.items():
        dest = os.path.join(dest_root, cat)
        if cat == "Blade":
            n_designs, n_parts = ipc.import_blade(src, dest, scale, y_up)
            print(f"pool-normalize: {cat} -> {n_designs} designs, {n_parts} parts ({dest})")
        else:
            n = ipc.import_flat(src, dest, scale, y_up)
            print(f"pool-normalize: {cat} -> {n} parts ({dest})")
    return dest_root


_STRIP_MATERIAL_TAG_RE = re.compile(r"_metal$", re.IGNORECASE)


def _scan_ratchet_side_core_pairs(root):
    """Real Beyblade X ratchets ship as two independently swappable pieces:
    a single-digit 'side' (the tooth/lobe pattern bare-numbered 0-9, e.g.
    "4.stl") and a two-digit-or-more 'core' insert whose number is the
    corpus's own height code (e.g. "50.stl"/"60.stl"/"70.stl"/"80.stl" —
    taller core = taller assembled ratchet). Both meshes are centered on the
    same CAD origin at the same radius band (verified: side and core are
    concentric, not z-stacked), so a pairing is just the two files placed in
    one combo folder — the existing multi-piece-ratchet convention (see
    build_combo's ratchet_src list handling), no boolean merge or per-part
    alignment needed. Cross-multiplies every side against every core so any
    pairing on disk is buildable, not just ones a designer happened to name
    together; catalog name follows the product convention '<side>-<core>'
    (e.g. "4-50")."""
    sides, cores = [], []
    for f in sorted(os.listdir(root)):
        if not f.lower().endswith(".stl"):
            continue
        stem = os.path.splitext(f)[0]
        core_stem = _STRIP_MATERIAL_TAG_RE.sub("", stem)
        if not core_stem.isdigit():
            continue
        n = int(core_stem)
        path = os.path.join(root, f)
        (sides if n < 10 else cores).append((n, path))

    out = []
    for side_n, side_path in sorted(sides):
        side_meta = _stl_meta(side_path)
        for core_n, core_path in sorted(cores):
            core_meta = _stl_meta(core_path)
            out.append({
                "name": f"{side_n}-{core_n}",
                "files": [side_path, core_path], "file": side_path,
                "z_min": min(side_meta["z_min"], core_meta["z_min"]),
                "z_max": max(side_meta["z_max"], core_meta["z_max"]),
                "r_max": max(side_meta["r_max"], core_meta["r_max"]),
                "side": side_n, "height_code": core_n,
            })
    return out


def _scan_flat_pool_category(root, ipc, tip_fn=None, skip_numeric=False):
    """Group a flat pool category dir ('Name (n).stl', possibly material-
    tagged) into one catalog entry per design name. Multiple numbered files
    sharing a Name are physical parts of ONE named part (e.g. real-world
    ratchet "M-85" ships as 2 STL pieces) — not separate selectable items —
    per the "(n)" convention import_pool_corpus.py already uses for Blade.
    The '_metal' tag import_flat appends isn't part of that grouping key,
    so it's stripped before grouping (never before material inference,
    which stays filename-based via analyze.infer_material). skip_numeric
    excludes bare-numeric stems (e.g. ratchet side/core files), which
    _scan_ratchet_side_core_pairs already catalogs as cross-product pairs —
    without this they'd also show up here as broken single-piece entries."""
    groups = {}
    for f in sorted(os.listdir(root)):
        if not f.lower().endswith(".stl"):
            continue
        stem = os.path.splitext(f)[0]
        core = _STRIP_MATERIAL_TAG_RE.sub("", stem)
        if skip_numeric and core.isdigit():
            continue
        name, n = ipc._design_group(core)
        groups.setdefault(name, []).append((n, f))

    out = []
    for name, items in sorted(groups.items()):
        files = [os.path.join(root, f) for _, f in sorted(items)]
        metas = [_stl_meta(p) for p in files]
        entry = {
            "name": name, "files": files, "file": files[0],
            "z_min": min(m["z_min"] for m in metas),
            "z_max": max(m["z_max"] for m in metas),
            "r_max": max(m["r_max"] for m in metas),
        }
        if tip_fn is not None:
            entry["tip"] = tip_fn(os.path.basename(files[0]))
        out.append(entry)
    return out


def _scan_pool_layer(corpus_root, pool_scale=100.0, pool_y_up=True):
    """A 'pool' corpus keeps parts in flat top-level Blade/Ratchet/Bit dirs
    (one shared bit/ratchet pool swapped across every blade) instead of
    per-design Models/ folders — see sim/import_pool_corpus.py, which
    normalizes such a corpus into this exact shape (auto-invoked here when
    the corpus is still raw OBJ). Each Blade subfolder becomes its own
    design entry; Ratchet/Bit become one shared pool entry, grouped by
    name so a multi-STL-piece part stays one selectable item."""
    from analyze import infer_bit_tip
    ipc = _load("import_pool_corpus")

    stl_root = _ensure_stl_pool(corpus_root, scale=pool_scale, y_up=pool_y_up)
    blade_root = os.path.join(stl_root, "Blade")
    ratchet_root = os.path.join(stl_root, "Ratchet")
    bit_root = os.path.join(stl_root, "Bit")
    if not any(os.path.isdir(p) for p in (blade_root, ratchet_root, bit_root)):
        return []

    entries = []
    if os.path.isdir(blade_root):
        for design in sorted(os.listdir(blade_root)):
            dpath = os.path.join(blade_root, design)
            if not os.path.isdir(dpath):
                continue
            stls = sorted(f for f in os.listdir(dpath) if f.lower().endswith(".stl"))
            if stls:
                entries.append({"name": design, "path": dpath,
                                 "blades": [{"folder": dpath, "parts": stls}],
                                 "bits": [], "ratchets": []})

    pool_label = os.path.basename(corpus_root.rstrip(os.sep))
    pool = {"name": f"{pool_label} (pool)",
            "path": stl_root, "blades": [], "bits": [], "ratchets": []}
    if os.path.isdir(bit_root):
        pool["bits"] = _scan_flat_pool_category(bit_root, ipc, infer_bit_tip)
    if os.path.isdir(ratchet_root):
        # bare-numeric side/core files cross-multiply into named pairs;
        # everything else (named multi-piece ratchets like "M-85", or
        # single-file ones like "Simple 9") keeps the old one-entry-per-
        # design grouping, numeric stems excluded so they aren't double-listed
        pool["ratchets"] = (_scan_ratchet_side_core_pairs(ratchet_root) +
                            _scan_flat_pool_category(ratchet_root, ipc, skip_numeric=True))
    if pool["bits"] or pool["ratchets"]:
        entries.append(pool)
    return entries


def scan(corpus_root, pool_scale=100.0, pool_y_up=True):
    """Walk the corpus for designs with Models/{Blade,Bit,Ratchet} component
    folders plus flat integrated designs; ratchet-named loose STLs anywhere in
    a design folder are cataloged too. Also recognizes a top-level pool
    layout, auto-normalizing it from raw OBJ if needed (see _scan_pool_layer /
    _ensure_stl_pool). Writes runtime/part_catalog.json."""
    from analyze import infer_bit_tip

    designs = _scan_pool_layer(corpus_root, pool_scale=pool_scale, pool_y_up=pool_y_up)
    for root, dirs, files in os.walk(corpus_root):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        entry = {"name": os.path.basename(root), "path": root,
                 "blades": [], "bits": [], "ratchets": []}
        # ratchet-named loose STLs at any design root (corpus convention is
        # loose, not Models/Ratchet — e.g. "... ratchet hooks.stl")
        for f in sorted(files):
            if f.lower().endswith(".stl") and "ratchet" in f.lower():
                p = os.path.join(root, f)
                meta = _stl_meta(p)
                meta.update({"file": p})
                entry["ratchets"].append(meta)
        models = os.path.join(root, "Models")
        if not os.path.isdir(models):
            if entry["ratchets"]:
                designs.append(entry)
            continue
        for sub in sorted(os.listdir(models)):
            subp = os.path.join(models, sub)
            if not os.path.isdir(subp):
                continue
            kind = sub.lower().rstrip("s")  # Blade/Blades, Bit/Bits
            stls = sorted(f for f in os.listdir(subp) if f.lower().endswith(".stl"))
            if kind in ("blade", "main blade", "assist blade"):
                if stls:
                    entry["blades"].append({
                        "folder": subp,
                        "parts": stls,
                    })
            elif kind == "bit":
                for f in stls:
                    p = os.path.join(subp, f)
                    meta = _stl_meta(p)
                    meta.update({"file": p, "tip": infer_bit_tip(f)})
                    entry["bits"].append(meta)
            elif kind == "ratchet":
                for f in stls:
                    p = os.path.join(subp, f)
                    meta = _stl_meta(p)
                    meta.update({"file": p})
                    entry["ratchets"].append(meta)
        if entry["blades"] or entry["bits"] or entry["ratchets"]:
            designs.append(entry)
        # loose bit collections (e.g. "Random Bit Designs") have Bit dirs at
        # odd depths — the walk above catches Models/ layouts; catch bare dirs
        # named like bits too:
    os.makedirs(os.path.dirname(CATALOG_PATH), exist_ok=True)
    catalog = {"corpus": corpus_root, "designs": designs}
    with open(CATALOG_PATH, "w") as f:
        json.dump(catalog, f, indent=2)
    n_blades = sum(len(d["blades"]) for d in designs)
    n_bits = sum(len(d["bits"]) for d in designs)
    print(f"catalog: {len(designs)} designs, {n_blades} blade sets, {n_bits} bits")
    print(f"wrote {CATALOG_PATH}")
    return catalog


def load_catalog():
    if not os.path.exists(CATALOG_PATH):
        print("no catalog yet — run: python sim/combo.py scan", file=sys.stderr)
        sys.exit(1)
    with open(CATALOG_PATH) as f:
        return json.load(f)


def list_parts(show_bits, show_blades, show_ratchets=False):
    cat = load_catalog()
    for d in cat["designs"]:
        lines = []
        if show_blades and d["blades"]:
            for b in d["blades"]:
                lines.append(f"    blade set: {len(b['parts'])} parts  ({os.path.relpath(b['folder'], cat['corpus'])})")
        if show_bits and d["bits"]:
            for b in d["bits"]:
                parts_note = f" ({len(b['files'])} parts)" if len(b.get("files") or []) > 1 else ""
                lines.append(f"    bit: {os.path.basename(b['file']):28s} tip={b['tip']:8s} "
                             f"z=[{b['z_min']},{b['z_max']}] r={b['r_max']}{parts_note}")
        if show_ratchets and d.get("ratchets"):
            for r in d["ratchets"]:
                parts_note = f" ({len(r['files'])} parts)" if len(r.get("files") or []) > 1 else ""
                label = r.get("name") or os.path.basename(r["file"])
                lines.append(f"    ratchet: {label:24s} "
                             f"z=[{r['z_min']},{r['z_max']}] r={r['r_max']}{parts_note}")
        if lines:
            print(f"{d['name']}")
            for l in lines:
                print(l)


def make_standard_ratchet(out_path):
    """Generate the STANDARD ratchet mesh: an original procedural 6-lobed
    annulus (nothing derived from any third-party part, so it is safe to
    generate anywhere). Sized to the corpus's native frame: outer radius
    ~12.5mm with gentle lobes, 4.5mm bore for the bit shaft, 8mm tall in the
    z=[-4,4] band real corpus ratchets occupy. Deterministic: same mesh every
    time."""
    import numpy as np
    import trimesh

    n = 96
    theta = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    r_out = 12.5 * (1.0 + 0.08 * np.cos(6.0 * theta))  # 6 ratchet lobes
    r_in = np.full(n, 4.5)
    z_lo, z_hi = -4.0, 4.0

    def ring(radii, z):
        return np.column_stack([radii * np.cos(theta), radii * np.sin(theta),
                                np.full(n, z)])

    # vertex layout: 4 rings of n (outer-bottom, outer-top, inner-bottom, inner-top)
    verts = np.concatenate([ring(r_out, z_lo), ring(r_out, z_hi),
                            ring(r_in, z_lo), ring(r_in, z_hi)])
    OB, OT, IB, IT = 0, n, 2 * n, 3 * n
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[OB + i, OB + j, OT + j], [OB + i, OT + j, OT + i]]  # outer wall
        faces += [[IB + i, IT + j, IB + j], [IB + i, IT + i, IT + j]]  # inner wall
        faces += [[OT + i, OT + j, IT + j], [OT + i, IT + j, IT + i]]  # top face
        faces += [[OB + i, IB + j, OB + j], [OB + i, IB + i, IB + j]]  # bottom face
    mesh = trimesh.Trimesh(vertices=verts, faces=np.array(faces), process=True)
    if not mesh.is_watertight:
        raise RuntimeError("standard ratchet generation produced a leaky mesh")
    mesh.export(out_path)
    return out_path


class IncompatibleCombo(ValueError):
    """The chosen parts fail assembly validation — an expected corpus-truth
    outcome ('some pairings are impossible'), distinct from bad arguments."""


def build_combo(blade_src, bit_src, name, out_root, ratchet_src=None, verbose=True):
    """Union the chosen blade parts + ratchet + bit into a fresh combo folder,
    then validate through the standard loader (off-axis/finite checks) and
    report props + stats. Incompatible pairings fail loudly. When neither the
    blade set nor --ratchet supplies a ratchet, the generated STANDARD ratchet
    is inserted as the middle layer so every assembled stack (and its render)
    is bit -> ratchet -> blade. ratchet_src accepts a single .stl path or a
    list of paths (a pool ratchet that ships as multiple physical pieces).

    Importable core: raises ValueError / IncompatibleCombo; returns the built
    combo dir. The CLI wrapper `build` maps these to the old exit codes."""
    match_mod = _load("match")
    stats_mod = _load("stats")

    # resolve blade source: a design folder (use its Models/Blade) or a Blade dir
    blade_dir = blade_src
    if os.path.isdir(os.path.join(blade_src, "Models", "Blade")):
        blade_dir = os.path.join(blade_src, "Models", "Blade")
    if not os.path.isdir(blade_dir):
        raise ValueError(f"blade source not found: {blade_src}")
    blade_stls = sorted(f for f in os.listdir(blade_dir) if f.lower().endswith(".stl"))
    if not blade_stls:
        raise ValueError(f"no STL parts in blade source: {blade_dir}")

    if not (os.path.isfile(bit_src) and bit_src.lower().endswith(".stl")):
        raise ValueError(f"bit source must be a .stl file: {bit_src}")

    # ratchet_src is normally a single .stl file; a pool ratchet that ships
    # as multiple physical STL pieces (e.g. real-world "M-85") is instead a
    # list of paths — every piece gets copied in as part of the same combo
    if isinstance(ratchet_src, (list, tuple)):
        ratchet_paths = list(ratchet_src)
        if not ratchet_paths or not all(
                os.path.isfile(p) and p.lower().endswith(".stl") for p in ratchet_paths):
            raise ValueError(f"ratchet source list must be existing .stl files: {ratchet_src}")
    elif ratchet_src is not None:
        if not (os.path.isfile(ratchet_src) and ratchet_src.lower().endswith(".stl")):
            raise ValueError(f"ratchet source must be a .stl file: {ratchet_src}")
        ratchet_paths = [ratchet_src]
    else:
        ratchet_paths = None

    out_dir = os.path.join(out_root, name)
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    os.makedirs(out_dir)
    for f in blade_stls:
        shutil.copy2(os.path.join(blade_dir, f), os.path.join(out_dir, f))
    # keep 'bit' in the filename so tip inference and is_bit detection work
    bit_name = os.path.basename(bit_src)
    if "bit" not in bit_name.lower():
        bit_name = "bit_" + bit_name
    shutil.copy2(bit_src, os.path.join(out_dir, bit_name))

    # ratchet middle layer: an explicit part, or the generated standard one
    # when the blade set doesn't already include a ratchet-role part (the
    # render stacker keys the role off 'ratchet' in the filename)
    has_ratchet = any("ratchet" in f.lower() for f in blade_stls)
    if ratchet_paths is not None:
        r_names = []
        for rp in ratchet_paths:
            r_name = os.path.basename(rp)
            if "ratchet" not in r_name.lower():
                r_name = "ratchet_" + r_name
            if "bit" in r_name.lower():  # never let a ratchet read as the bit
                r_name = r_name.replace("bit", "rt")
            stem, ext = os.path.splitext(r_name)
            dupe_i = 1
            while r_name in r_names:  # multi-piece names are already unique
                r_name = f"{stem}_{dupe_i}{ext}"  # in practice; guard anyway
                dupe_i += 1
            shutil.copy2(rp, os.path.join(out_dir, r_name))
            r_names.append(r_name)
        ratchet_note = f"ratchet: {', '.join(r_names)}"
    elif not has_ratchet:
        make_standard_ratchet(os.path.join(out_dir, "ratchet_standard.stl"))
        ratchet_note = "ratchet: ratchet_standard.stl (generated default)"
    else:
        ratchet_note = "ratchet: from blade set"

    # when the parts came from a mis-framed category pool (each category exported
    # in its own frame), collapse them onto the shared floor so the assembly is a
    # genuine shared-origin combo before validation. No-op for parts that already
    # share a frame (Community Designs), so nothing existing changes.
    align_pool_stack(out_dir, verbose=verbose)

    # validate through the standard BYO loader — same rejection path a match uses
    try:
        props = match_mod.load_top(out_dir)
    except match_mod.LoadError as e:
        shutil.rmtree(out_dir)
        raise IncompatibleCombo(str(e))

    # mate sanity: the bit tip should be the assembly's lowest point
    import trimesh
    import numpy as np
    bit_mesh = trimesh.load(os.path.join(out_dir, bit_name), force="mesh")
    bit_zmin = float(bit_mesh.vertices[:, 2].min())
    blade_zmin = min(float(trimesh.load(os.path.join(out_dir, f), force="mesh").vertices[:, 2].min())
                     for f in blade_stls)
    if verbose and blade_zmin < bit_zmin - 2.0:
        print(f"note: blade extends {bit_zmin - blade_zmin:.1f}mm below the bit tip — "
              f"this pairing may not sit cleanly on its tip")

    if verbose:
        block = stats_mod.compute_stats(props)
        print(f"built combo -> {out_dir}  ({ratchet_note})")
        print(stats_mod.render_panel(block))
    return out_dir


def build(blade_src, bit_src, name, out_root, ratchet_src=None):
    """CLI wrapper around build_combo: same messages and exit codes as before
    (1 = bad arguments, 2 = incompatible pairing)."""
    try:
        return build_combo(blade_src, bit_src, name, out_root,
                           ratchet_src=ratchet_src, verbose=True)
    except IncompatibleCombo as e:
        print(f"INCOMPATIBLE: {e}", file=sys.stderr)
        print("(designer quirks make some pairings impossible — try parts that "
              "share the standard frame)", file=sys.stderr)
        sys.exit(2)
    except ValueError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description="Mix-and-match combo builder")
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_scan = sub.add_parser("scan")
    p_scan.add_argument("--corpus", default=os.path.join(REPO, "Community Designs"))
    p_scan.add_argument("--pool-scale", type=float, default=100.0,
                        help="unit scale applied when auto-normalizing a raw "
                             "OBJ pool corpus (e.g. the real 'Beyblade X STL' "
                             "drop) — ignored for already-STL corpora")
    p_scan.add_argument("--pool-y-up", action=argparse.BooleanOptionalAction,
                        default=True,
                        help="raw pool source uses Y as the spin axis, "
                             "rotated to Z (default); pass --no-pool-y-up if "
                             "the source is already Z-up")
    p_list = sub.add_parser("list")
    p_list.add_argument("--bits", action="store_true")
    p_list.add_argument("--blades", action="store_true")
    p_list.add_argument("--ratchets", action="store_true")
    p_build = sub.add_parser("build")
    p_build.add_argument("--blade", required=True)
    p_build.add_argument("--bit", required=True)
    p_build.add_argument("--ratchet", default=None,
                         help="ratchet .stl, or comma-separated .stl paths "
                              "for a ratchet that ships as multiple physical "
                              "pieces; omitted -> generated standard ratchet "
                              "when the blade set has none")
    p_build.add_argument("--name", required=True)
    p_build.add_argument("--out-root", default=os.path.join(REPO, "runtime", "combos"))
    args = parser.parse_args()

    if args.cmd == "scan":
        scan(args.corpus, pool_scale=args.pool_scale, pool_y_up=args.pool_y_up)
    elif args.cmd == "list":
        any_flag = args.bits or args.blades or args.ratchets
        list_parts(args.bits or not any_flag, args.blades or not any_flag,
                   args.ratchets or not any_flag)
    elif args.cmd == "build":
        ratchet = args.ratchet.split(",") if args.ratchet and "," in args.ratchet else args.ratchet
        build(args.blade, args.bit, args.name, args.out_root,
              ratchet_src=ratchet)


if __name__ == "__main__":
    main()
