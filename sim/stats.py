"""sim/stats.py — Unit 4: read-only derived-stats panel (headless core)

Every displayed stat is computed from precompute.py's props schema — never
authored, never special-cased per design (docs/collider-design-brief.md §8).
STAT_DEFS is the written stat -> source-fields -> formula mapping required by
docs/unit-4-acceptance-criteria.md criterion 1. The JSON output is what any
UI (Godot panel included) renders; the UI never computes stats itself.

Usage:
    python sim/stats.py <combo_folder_or_props.json> [--json out.json]

The path is required and explicit — the panel operates on whatever was loaded,
never a bundled example (criterion 4).
"""
import sys
import os
import json
import math
import argparse

# Reference scales: Tier-0 Reference A (PagodaCalm) — measured, not authored.
# Used only as normalization denominators so displayed 0-100 scores are
# comparable across designs; every score remains a monotonic function of the
# design's own geometry.
REF = {
    "mass_g": 44.6,
    "I_spin": 15680.0,
    "I_per_mass": 15680.0 / 44.6,
    "roundness": 0.060,
    "com_height_ratio": 0.242,
}

STAT_DEFS = {
    "weight_g": {
        "source": ["total_mass_g"],
        "formula": "total_mass_g (direct, grams)",
    },
    "size_mm": {
        "source": ["r_env"],
        "formula": "mean(r_env) (mean contact radius, mm)",
    },
    "stamina": {
        "source": ["I_spin", "total_mass_g"],
        "formula": "50 * (I_spin/total_mass_g) / REF.I_per_mass "
                   "(spin persistence: per-body drag scales with mass/I_spin, "
                   "so topple time scales with I_spin/mass; 50 = Reference A)",
    },
    "attack": {
        "source": ["r_env"],
        "formula": "50 * (roundness/REF.roundness) * sqrt(lobes/8) where "
                   "roundness = std(r_env)/mean(r_env), lobes = local maxima "
                   "above mean+0.5*std (contour slope drives collision "
                   "restitution boost K_LOBE_REST; 50 = Reference A)",
    },
    "defense": {
        "source": ["total_mass_g", "com_height_ratio"],
        "formula": "50 * (total_mass_g/REF.mass_g) * "
                   "((1-com_height_ratio)/(1-REF.com_height_ratio)) "
                   "(knockback dv = J/mass; low COM resists topple; "
                   "50 = Reference A)",
    },
    "balance": {
        "source": ["com_height_ratio"],
        "formula": "100 * (1 - com_height_ratio) (COM height fraction, "
                   "inverted: grounded=high, tippy=low)",
    },
}


class StatsError(Exception):
    pass


def _contour_metrics(r_env):
    n = len(r_env)
    r_mean = sum(r_env) / n
    r_std = math.sqrt(sum((r - r_mean) ** 2 for r in r_env) / n)
    if r_mean <= 0:
        raise StatsError("degenerate r_env contour (non-positive mean radius)")
    roundness = r_std / r_mean
    thresh = r_mean + 0.5 * r_std
    above = [r > thresh for r in r_env]
    lobes = sum(1 for i in range(n) if above[i] and not above[i - 1])
    return r_mean, r_std, roundness, lobes


def compute_stats(props):
    """props (precompute.py schema) -> ordered stat dict. Raises StatsError on
    degenerate input — never fabricates a plausible stat block from garbage."""
    for k in ("total_mass_g", "I_spin", "com_height_ratio", "r_env"):
        if k not in props:
            raise StatsError(f"props missing required field {k!r}")
    mass = float(props["total_mass_g"])
    I_spin = float(props["I_spin"])
    com_hr = float(props["com_height_ratio"])
    r_env = [float(v) for v in props["r_env"]]

    if mass <= 0 or I_spin <= 0 or not r_env:
        raise StatsError("degenerate props: non-positive mass/I_spin or empty r_env")

    r_mean, r_std, roundness, lobes = _contour_metrics(r_env)

    return {
        "name": props.get("name", "unknown"),
        "stats": {
            "weight_g": round(mass, 1),
            "size_mm": round(r_mean, 1),
            "stamina": round(50.0 * (I_spin / mass) / REF["I_per_mass"], 1),
            "attack": round(50.0 * (roundness / REF["roundness"]) * math.sqrt(max(lobes, 0) / 8.0), 1),
            "defense": round(50.0 * (mass / REF["mass_g"])
                             * ((1.0 - com_hr) / (1.0 - REF["com_height_ratio"])), 1),
            "balance": round(100.0 * (1.0 - com_hr), 1),
        },
        "raw": {
            "total_mass_g": mass,
            "I_spin": I_spin,
            "com_height_ratio": com_hr,
            "r_mean_mm": round(r_mean, 3),
            "r_std_mm": round(r_std, 3),
            "roundness": round(roundness, 4),
            "lobes": lobes,
            "bit_tip": props.get("bit_tip", "unknown"),
            "n_parts": props.get("n_parts", 0),
        },
        "defs": {k: v["formula"] for k, v in STAT_DEFS.items()},
    }


def render_panel(stat_block):
    """Deterministic text panel (same input -> byte-identical output)."""
    s = stat_block["stats"]
    r = stat_block["raw"]
    lines = [
        f"═══ {stat_block['name']} ═══",
        f"  weight  {s['weight_g']:7.1f} g",
        f"  size    {s['size_mm']:7.1f} mm",
        f"  stamina {s['stamina']:7.1f}",
        f"  attack  {s['attack']:7.1f}",
        f"  defense {s['defense']:7.1f}",
        f"  balance {s['balance']:7.1f}",
        f"  ── geometry: I_spin={r['I_spin']:.3e} g·mm²  COM h={r['com_height_ratio']:.3f}"
        f"  roundness={r['roundness']:.3f}  lobes={r['lobes']}  bit={r['bit_tip']}",
    ]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Derived-stats panel (read-only)")
    parser.add_argument("path", nargs="?", default=None,
                        help="combo folder or props JSON (required, no default)")
    parser.add_argument("--json", default=None, help="also write the stat block as JSON")
    args = parser.parse_args()

    if not args.path:
        print("ERROR: a design path is required — the stats panel operates on "
              "whatever was loaded, never a bundled example", file=sys.stderr)
        sys.exit(1)

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "match", os.path.join(os.path.dirname(os.path.abspath(__file__)), "match.py"))
    match_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(match_mod)

    try:
        props = match_mod.load_top(args.path)
        block = compute_stats(props)
    except (match_mod.LoadError, StatsError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)

    print(render_panel(block))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(block, f, indent=2, sort_keys=True)
        print(f"\nwrote {args.json}")


if __name__ == "__main__":
    main()
