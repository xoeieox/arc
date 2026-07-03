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
    python sim/combo.py list   [--bits] [--blades]
    python sim/combo.py build --blade <design-or-Blade-folder> --bit <bit .stl>
                              --name MyCombo [--out-root runtime/combos]

`build` output is a normal combo folder — the whole existing pipeline
(precompute, stats, GLB export, matches, the Godot folder picker) consumes it
with no special cases.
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


def scan(corpus_root):
    """Walk the corpus for designs with Models/{Blade,Bit} component folders
    plus flat integrated designs; write runtime/part_catalog.json."""
    from analyze import infer_bit_tip

    designs = []
    for root, dirs, files in os.walk(corpus_root):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        models = os.path.join(root, "Models")
        if not os.path.isdir(models):
            continue
        entry = {"name": os.path.basename(root), "path": root, "blades": [], "bits": []}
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
        if entry["blades"] or entry["bits"]:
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


def list_parts(show_bits, show_blades):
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
        if lines:
            print(f"{d['name']}")
            for l in lines:
                print(l)


def build(blade_src, bit_src, name, out_root):
    """Union the chosen blade parts + bit into a fresh combo folder, then
    validate through the standard loader (off-axis/finite checks) and report
    props + stats. Incompatible pairings fail loudly."""
    match_mod = _load("match")
    stats_mod = _load("stats")

    # resolve blade source: a design folder (use its Models/Blade) or a Blade dir
    blade_dir = blade_src
    if os.path.isdir(os.path.join(blade_src, "Models", "Blade")):
        blade_dir = os.path.join(blade_src, "Models", "Blade")
    if not os.path.isdir(blade_dir):
        print(f"ERROR: blade source not found: {blade_src}", file=sys.stderr)
        sys.exit(1)
    blade_stls = sorted(f for f in os.listdir(blade_dir) if f.lower().endswith(".stl"))
    if not blade_stls:
        print(f"ERROR: no STL parts in blade source: {blade_dir}", file=sys.stderr)
        sys.exit(1)

    if not (os.path.isfile(bit_src) and bit_src.lower().endswith(".stl")):
        print(f"ERROR: bit source must be a .stl file: {bit_src}", file=sys.stderr)
        sys.exit(1)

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

    # validate through the standard BYO loader — same rejection path a match uses
    try:
        props = match_mod.load_top(out_dir)
    except match_mod.LoadError as e:
        shutil.rmtree(out_dir)
        print(f"INCOMPATIBLE: {e}", file=sys.stderr)
        print("(designer quirks make some pairings impossible — try parts that "
              "share the standard frame)", file=sys.stderr)
        sys.exit(2)

    # mate sanity: the bit tip should be the assembly's lowest point
    import trimesh
    import numpy as np
    bit_mesh = trimesh.load(os.path.join(out_dir, bit_name), force="mesh")
    bit_zmin = float(bit_mesh.vertices[:, 2].min())
    blade_zmin = min(float(trimesh.load(os.path.join(out_dir, f), force="mesh").vertices[:, 2].min())
                     for f in blade_stls)
    if blade_zmin < bit_zmin - 2.0:
        print(f"note: blade extends {bit_zmin - blade_zmin:.1f}mm below the bit tip — "
              f"this pairing may not sit cleanly on its tip")

    block = stats_mod.compute_stats(props)
    print(f"built combo -> {out_dir}")
    print(stats_mod.render_panel(block))
    return out_dir


def main():
    parser = argparse.ArgumentParser(description="Mix-and-match combo builder")
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_scan = sub.add_parser("scan")
    p_scan.add_argument("--corpus", default=os.path.join(REPO, "Community Designs"))
    p_list = sub.add_parser("list")
    p_list.add_argument("--bits", action="store_true")
    p_list.add_argument("--blades", action="store_true")
    p_build = sub.add_parser("build")
    p_build.add_argument("--blade", required=True)
    p_build.add_argument("--bit", required=True)
    p_build.add_argument("--name", required=True)
    p_build.add_argument("--out-root", default=os.path.join(REPO, "runtime", "combos"))
    args = parser.parse_args()

    if args.cmd == "scan":
        scan(args.corpus)
    elif args.cmd == "list":
        show_bits = args.bits or not args.blades
        show_blades = args.blades or not args.bits
        list_parts(show_bits, show_blades)
    elif args.cmd == "build":
        build(args.blade, args.bit, args.name, args.out_root)


if __name__ == "__main__":
    main()
