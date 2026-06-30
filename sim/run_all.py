"""sim/run_all.py — end-to-end pipeline: folder -> precompute -> simulate -> score

Usage:
    python sim/run_all.py <combo_folder> [--props-out props.json] [--traj-out trajectory.json]

Exits 0 iff all 5 score criteria pass.
"""
import sys
import os
import argparse
import importlib.util
import json
import shutil


def main():
    parser = argparse.ArgumentParser(description="End-to-end pipeline")
    parser.add_argument("folder", help="Combo STL folder")
    parser.add_argument("--props-out", default="props.json")
    parser.add_argument("--traj-out", default="trajectory.json")
    parser.add_argument("--params", default="sim/params.py")
    args = parser.parse_args()

    sim_dir = os.path.dirname(os.path.abspath(__file__))

    # Step 1: precompute
    print("=== Step 1: precompute ===")
    pre_path = os.path.join(sim_dir, "precompute.py")
    spec = importlib.util.spec_from_file_location("precompute", pre_path)
    pre_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pre_mod)
    pre_mod.precompute(args.folder, args.props_out)

    # Step 2: simulate
    print("\n=== Step 2: simulate ===")
    sim_path = os.path.join(sim_dir, "simulate.py")
    spec = importlib.util.spec_from_file_location("simulate", sim_path)
    sim_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim_mod)

    with open(args.props_out) as f:
        props = json.load(f)

    params_spec = importlib.util.spec_from_file_location("params", args.params)
    params_mod = importlib.util.module_from_spec(params_spec)
    params_spec.loader.exec_module(params_mod)

    sim_mod.simulate(props, params_mod, args.traj_out)

    # Step 3: score
    print("\n=== Step 3: score ===")
    score_path = os.path.join(sim_dir, "score.py")
    spec = importlib.util.spec_from_file_location("score", score_path)
    score_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(score_mod)

    ok = score_mod.score(args.traj_out, args.props_out, args.params)

    # Copy trajectory to godot/ if it exists
    godot_dir = os.path.join(os.path.dirname(sim_dir), "godot")
    if os.path.isdir(godot_dir):
        dst = os.path.join(godot_dir, "trajectory.json")
        shutil.copy2(args.traj_out, dst)
        print(f"\nCopied trajectory -> {dst}")

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
