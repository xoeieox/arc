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
                              [--ratchet <ratchet .stl>] --name MyCombo
                              [--out-root runtime/combos]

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
import json
import shutil
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

CATALOG_PATH = os.path.join(REPO, "runtime", "part_catalog.json")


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


def _scan_pool_layer(corpus_root):
    """A 'pool' corpus keeps parts in flat top-level Blade/Ratchet/Bit dirs
    (one shared bit/ratchet pool swapped across every blade) instead of
    per-design Models/ folders — see sim/import_pool_corpus.py, which
    normalizes such a corpus into this exact shape. Each Blade subfolder
    becomes its own design entry; Ratchet/Bit become one shared pool entry."""
    from analyze import infer_bit_tip

    blade_root = os.path.join(corpus_root, "Blade")
    ratchet_root = os.path.join(corpus_root, "Ratchet")
    bit_root = os.path.join(corpus_root, "Bit")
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

    pool = {"name": f"{os.path.basename(corpus_root.rstrip(os.sep))} (pool)",
            "path": corpus_root, "blades": [], "bits": [], "ratchets": []}
    if os.path.isdir(bit_root):
        for f in sorted(os.listdir(bit_root)):
            if not f.lower().endswith(".stl"):
                continue
            p = os.path.join(bit_root, f)
            meta = _stl_meta(p)
            meta.update({"file": p, "tip": infer_bit_tip(f)})
            pool["bits"].append(meta)
    if os.path.isdir(ratchet_root):
        for f in sorted(os.listdir(ratchet_root)):
            if not f.lower().endswith(".stl"):
                continue
            p = os.path.join(ratchet_root, f)
            meta = _stl_meta(p)
            meta.update({"file": p})
            pool["ratchets"].append(meta)
    if pool["bits"] or pool["ratchets"]:
        entries.append(pool)
    return entries


def scan(corpus_root):
    """Walk the corpus for designs with Models/{Blade,Bit,Ratchet} component
    folders plus flat integrated designs; ratchet-named loose STLs anywhere in
    a design folder are cataloged too. Also recognizes a top-level pool
    layout (see _scan_pool_layer). Writes runtime/part_catalog.json."""
    from analyze import infer_bit_tip

    designs = _scan_pool_layer(corpus_root)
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
                lines.append(f"    bit: {os.path.basename(b['file']):28s} tip={b['tip']:8s} "
                             f"z=[{b['z_min']},{b['z_max']}] r={b['r_max']}")
        if show_ratchets and d.get("ratchets"):
            for r in d["ratchets"]:
                lines.append(f"    ratchet: {os.path.basename(r['file']):24s} "
                             f"z=[{r['z_min']},{r['z_max']}] r={r['r_max']}")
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
    is bit -> ratchet -> blade.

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

    if ratchet_src is not None and not (os.path.isfile(ratchet_src)
                                        and ratchet_src.lower().endswith(".stl")):
        raise ValueError(f"ratchet source must be a .stl file: {ratchet_src}")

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
    if ratchet_src is not None:
        r_name = os.path.basename(ratchet_src)
        if "ratchet" not in r_name.lower():
            r_name = "ratchet_" + r_name
        if "bit" in r_name.lower():  # never let a ratchet read as the bit
            r_name = r_name.replace("bit", "rt")
        shutil.copy2(ratchet_src, os.path.join(out_dir, r_name))
        ratchet_note = f"ratchet: {r_name}"
    elif not has_ratchet:
        make_standard_ratchet(os.path.join(out_dir, "ratchet_standard.stl"))
        ratchet_note = "ratchet: ratchet_standard.stl (generated default)"
    else:
        ratchet_note = "ratchet: from blade set"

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
    p_list = sub.add_parser("list")
    p_list.add_argument("--bits", action="store_true")
    p_list.add_argument("--blades", action="store_true")
    p_list.add_argument("--ratchets", action="store_true")
    p_build = sub.add_parser("build")
    p_build.add_argument("--blade", required=True)
    p_build.add_argument("--bit", required=True)
    p_build.add_argument("--ratchet", default=None,
                         help="ratchet .stl; omitted -> generated standard "
                              "ratchet when the blade set has none")
    p_build.add_argument("--name", required=True)
    p_build.add_argument("--out-root", default=os.path.join(REPO, "runtime", "combos"))
    args = parser.parse_args()

    if args.cmd == "scan":
        scan(args.corpus)
    elif args.cmd == "list":
        any_flag = args.bits or args.blades or args.ratchets
        list_parts(args.bits or not any_flag, args.blades or not any_flag,
                   args.ratchets or not any_flag)
    elif args.cmd == "build":
        build(args.blade, args.bit, args.name, args.out_root,
              ratchet_src=args.ratchet)


if __name__ == "__main__":
    main()
