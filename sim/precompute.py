"""sim/precompute.py — STL combo folder -> props.json

Usage:
    python sim/precompute.py <combo_folder> [--out props.json]
"""
import sys
import os
import json
import argparse

# Bring in analyze_folder from the battling-tops-stl workspace
_ANALYZE_DIR = "/home/jellyfish/battling-tops-stl"
sys.path.insert(0, _ANALYZE_DIR)
from analyze import analyze_folder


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
    args = parser.parse_args()

    if not os.path.isdir(args.folder):
        print(f"ERROR: not a directory: {args.folder}", file=sys.stderr)
        sys.exit(1)

    precompute(args.folder, args.out)


if __name__ == "__main__":
    main()
