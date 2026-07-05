"""sim/import_pool_corpus.py — normalize a third-party "pool" parts corpus
into STL, in Arc's mm / Z-spin-axis convention, for use with combo.py.

A pool corpus differs from the Community Designs convention (per-design
folders with a Models/{Blade,Bit,Ratchet} layout): parts are pooled by
*category* at the corpus root (a Blade/ folder holding every blade design's
parts, a Ratchet/ folder holding every ratchet, a Bit/ folder holding every
bit), because the layer is meant to be freely swapped across designs rather
than bundled with one. Multi-part blade designs are distinguished by a
"Name (n).ext" filename convention — files sharing a Name before the
"(n)" suffix belong to the same design.

Two corrections are needed before such a pool is usable by the rest of the
pipeline, since analyze.py/combo.py assume mm units and a Z spin axis (tip at
min z, matching every existing fixture and the generated standard ratchet's
z=[-4,4] band):

  - unit scale: many hobbyist CAD exports use a 1-unit=1cm (or looser)
    convention rather than mm; a wrong scale silently corrupts every derived
    mass/inertia number. Pass --scale to correct it (verify against a known
    real-world part dimension before trusting the default).
  - axis convention: some exporters emit Y-up (thin axis = Y, not Z). This
    script rotates +90 deg about X (a proper, orientation-preserving
    rotation: x'=x, y'=-z, z'=y) when --y-up is passed, so the spin axis
    lands on Z with the tip end still at min z.

Only files directly under the requested category directories are converted
(no recursion into sibling categories the caller didn't ask for) — a pool
corpus is expected to hold other, unrelated category folders that this tool
should leave untouched.

Usage:
    python sim/import_pool_corpus.py --source "<pool corpus root>" \\
        --dest "<pool corpus root>/_normalized" \\
        --scale 100.0 --y-up \\
        [--categories Blade,Ratchet,Bit]
"""
import os
import re
import sys
import argparse

import numpy as np
import trimesh

PART_SUFFIX_RE = re.compile(r"^(?P<name>.+?)\s*\((?P<n>\d+)\)$")
METAL_HINT_RE = re.compile(r"metal|steel|iron|brass|copper|alum", re.IGNORECASE)


def _design_group(stem):
    """Split 'Name (n)' into ('Name', n); bare 'Name' groups as itself, n=1."""
    m = PART_SUFFIX_RE.match(stem)
    if m:
        return m.group("name").strip(), int(m.group("n"))
    return stem, 1


def _obj_group_is_metal(path):
    """Some exporters carry material only in the OBJ's internal 'g <name>'
    group tag (e.g. 'g Blade_metal'), not the filename — analyze.py's
    material inference is filename-only, so callers that rename parts must
    smuggle this hint back into the output filename or silently lose it."""
    if not path.lower().endswith(".obj"):
        return False
    try:
        with open(path, "r", errors="ignore") as f:
            for line in f:
                if line.startswith("g "):
                    return bool(METAL_HINT_RE.search(line))
    except OSError:
        pass
    return False


def _convert_mesh(path, scale, y_up):
    mesh = trimesh.load(path, force="mesh")
    if y_up:
        v = mesh.vertices
        mesh.vertices = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])
    mesh.vertices = mesh.vertices * scale
    return mesh


def import_blade(src_dir, dest_dir, scale, y_up):
    groups = {}
    for f in sorted(os.listdir(src_dir)):
        if f.startswith(".") or not f.lower().endswith((".obj", ".stl")):
            continue
        stem = os.path.splitext(f)[0]
        name, n = _design_group(stem)
        groups.setdefault(name, []).append((n, f))

    n_designs = 0
    n_parts = 0
    for name, files in sorted(groups.items()):
        out_dir = os.path.join(dest_dir, name)
        os.makedirs(out_dir, exist_ok=True)
        for n, f in sorted(files):
            src_path = os.path.join(src_dir, f)
            mesh = _convert_mesh(src_path, scale, y_up)
            tag = "_metal" if _obj_group_is_metal(src_path) else ""
            out_name = f"part_{n}{tag}.stl"
            mesh.export(os.path.join(out_dir, out_name))
            n_parts += 1
        n_designs += 1
    return n_designs, n_parts


def import_flat(src_dir, dest_dir, scale, y_up):
    os.makedirs(dest_dir, exist_ok=True)
    n = 0
    for f in sorted(os.listdir(src_dir)):
        if f.startswith(".") or not f.lower().endswith((".obj", ".stl")):
            continue
        stem = os.path.splitext(f)[0]
        src_path = os.path.join(src_dir, f)
        mesh = _convert_mesh(src_path, scale, y_up)
        tag = "_metal" if (_obj_group_is_metal(src_path) and "metal" not in stem.lower()) else ""
        mesh.export(os.path.join(dest_dir, f"{stem}{tag}.stl"))
        n += 1
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", required=True)
    ap.add_argument("--dest", required=True)
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--y-up", action="store_true",
                     help="source uses Y as the spin axis; rotate to Z")
    ap.add_argument("--categories", default="Blade,Ratchet,Bit")
    args = ap.parse_args()

    cats = [c.strip() for c in args.categories.split(",") if c.strip()]
    for cat in cats:
        src_dir = os.path.join(args.source, cat)
        if not os.path.isdir(src_dir):
            print(f"skip {cat}: not found under {args.source}", file=sys.stderr)
            continue
        dest_dir = os.path.join(args.dest, cat)
        if cat.lower() == "blade":
            n_designs, n_parts = import_blade(src_dir, dest_dir, args.scale, args.y_up)
            print(f"{cat}: {n_designs} designs, {n_parts} parts -> {dest_dir}")
        else:
            n = import_flat(src_dir, dest_dir, args.scale, args.y_up)
            print(f"{cat}: {n} parts -> {dest_dir}")


if __name__ == "__main__":
    main()
