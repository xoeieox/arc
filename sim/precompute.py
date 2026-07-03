"""sim/precompute.py — STL combo folder -> props.json (+ optional render GLB)

Usage:
    python sim/precompute.py <combo_folder> [--out props.json] [--glb top.glb]

The GLB is a render-only artifact for the Godot shell (real geometry, per-part
PBR materials inferred the same way physics materials are). It is derived from
whatever folder was loaded at runtime and belongs in gitignored runtime output,
never in the repo or a shipped build (zero-bundled-designs invariant).
"""
import sys
import os
import json
import argparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import analyze_folder, scan_folder, load_mesh


def export_glb(folder, out_path):
    """Load the combo's STL parts and export one GLB with per-part materials
    (steel = bright metallic, plastic = deterministic per-name color)."""
    import trimesh
    import hashlib
    import colorsys

    parts = scan_folder(folder)
    meshes = []
    for path, fname, mat, density, is_bit in parts:
        mesh = load_mesh(path)
        if mesh is None:
            continue
        if mat == "steel":
            base = [0.83, 0.85, 0.88, 1.0]
            metallic, rough = 0.95, 0.30
        else:
            hue = int(hashlib.sha256(fname.lower().encode()).hexdigest(), 16) % 360 / 360.0
            r, g, b = colorsys.hsv_to_rgb(hue, 0.55, 0.85)
            base = [r, g, b, 1.0]
            metallic, rough = 0.05, 0.55
        mesh.visual = trimesh.visual.TextureVisuals(
            material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=base, metallicFactor=metallic, roughnessFactor=rough))
        meshes.append(mesh)
    if not meshes:
        raise ValueError(f"no loadable STL parts in {folder}")
    trimesh.Scene(meshes).export(out_path)
    return out_path


def precompute(folder, out_path="props.json"):
    result = analyze_folder(folder)
    if result is None:
        print(f"ERROR: no STL files found in {folder}", file=sys.stderr)
        sys.exit(1)

    props = {
        "name": result["name"],
        "total_mass_g": round(result["total_mass"], 4),
        "I_spin": round(result["I_spin"], 2),
        "com_height_ratio": round(result["com_height_ratio"], 6),
        "r_env": [round(float(v), 4) for v in result["r_env"]],
        "bit_tip": result["bit_tip"],
        "n_parts": result["n_parts"],
    }
    if result.get("warnings"):
        props["warnings"] = result["warnings"]
        for w in result["warnings"]:
            print(f"  WARNING: {w}", file=sys.stderr)

    with open(out_path, "w") as f:
        json.dump(props, f, indent=2)

    print(f"precompute: wrote {out_path}")
    print(f"  name          : {props['name']}")
    print(f"  total_mass_g  : {props['total_mass_g']:.1f} g")
    print(f"  I_spin        : {props['I_spin']:.3e} g*mm^2")
    print(f"  com_height_ratio: {props['com_height_ratio']:.3f}")
    print(f"  bit_tip       : {props['bit_tip']}")
    print(f"  n_parts       : {props['n_parts']}")

    return props


def main():
    parser = argparse.ArgumentParser(description="STL combo folder -> props.json")
    parser.add_argument("folder", help="Path to combo folder containing STL parts")
    parser.add_argument("--out", default="props.json", help="Output path (default: props.json)")
    parser.add_argument("--glb", default=None, help="Also export a render GLB here")
    args = parser.parse_args()

    if not os.path.isdir(args.folder):
        print(f"ERROR: not a directory: {args.folder}", file=sys.stderr)
        sys.exit(1)

    precompute(args.folder, args.out)
    if args.glb:
        export_glb(args.folder, args.glb)
        print(f"  render glb    : {args.glb}")


if __name__ == "__main__":
    main()
