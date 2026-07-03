"""sim/score_stats.py — Unit 4 gate per docs/unit-4-acceptance-criteria.md.
[PASS]/[FAIL] report, exit 0 iff all 4 criteria pass. Anti-gaming self-tests
(degenerate-input, identical-input) run FIRST and abort with SCORER ERROR.

Usage:
    python sim/score_stats.py [--props-a props.json] [--props-b props_ref_b.json]
"""
import sys
import os
import json
import re
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))

spec = importlib.util.spec_from_file_location("stats", os.path.join(SIM_DIR, "stats.py"))
stats_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stats_mod)


# --------------------------------------------------------------------------
# Anti-gaming self-tests
# --------------------------------------------------------------------------
def self_tests(props_a):
    # Degenerate input: all-zero props must NOT yield a plausible stat block.
    degenerate = {"name": "garbage", "total_mass_g": 0.0, "I_spin": 0.0,
                  "com_height_ratio": 0.0, "r_env": [0.0] * 360}
    try:
        block = stats_mod.compute_stats(degenerate)
        # if it returned, it must be honestly bottomed out, not plausible
        vals = [v for v in block["stats"].values() if isinstance(v, (int, float))]
        if any(v > 0 for v in vals):
            print("SCORER ERROR: degenerate (all-zero) props produced a "
                  "plausible-looking stat block — the panel has a fabrication "
                  "path independent of real props", file=sys.stderr)
            sys.exit(2)
    except stats_mod.StatsError:
        pass  # clear error is the expected honest outcome

    # Identical input twice -> byte-identical output (no hidden state/randomness)
    b1 = stats_mod.compute_stats(json.loads(json.dumps(props_a)))
    b2 = stats_mod.compute_stats(json.loads(json.dumps(props_a)))
    r1 = stats_mod.render_panel(b1)
    r2 = stats_mod.render_panel(b2)
    if json.dumps(b1, sort_keys=True) != json.dumps(b2, sort_keys=True) or r1 != r2:
        print("SCORER ERROR: identical input produced non-identical output — "
              "hidden randomness/state contradicts 'every number read from "
              "geometry'", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_documented_mapping():
    """Every displayed stat has a documented source+formula, and no numeric
    special-casing per design name exists in the panel code."""
    block = stats_mod.compute_stats({"name": "x", "total_mass_g": 50.0,
                                     "I_spin": 20000.0, "com_height_ratio": 0.25,
                                     "r_env": [25.0 + (i % 20) * 0.2 for i in range(360)]})
    displayed = set(block["stats"].keys())
    documented = set(stats_mod.STAT_DEFS.keys())
    all_documented = displayed <= documented
    has_sources = all("source" in d and "formula" in d
                      for d in stats_mod.STAT_DEFS.values())

    # grep the panel source for per-design special-casing: any comparison of a
    # name against a string literal, or name used in a conditional
    src = open(os.path.join(SIM_DIR, "stats.py")).read()
    suspicious = re.findall(r'if\s+[^\n]*(?<!_)name(?!_)[^\n]*==\s*["\']', src)
    no_special_casing = len(suspicious) == 0
    return {"pass": all_documented and has_sources and no_special_casing,
            "all_documented": all_documented, "has_sources": has_sources,
            "no_special_casing": no_special_casing,
            "undocumented": sorted(displayed - documented)}


def crit2_geometry_changes_stats(props_a, props_b):
    """Different real geometry -> different stats, tracking prop deltas in the
    expected direction."""
    a = stats_mod.compute_stats(props_a)["stats"]
    b = stats_mod.compute_stats(props_b)["stats"]
    different = a != b

    checks = []
    # higher I_spin/mass -> higher stamina
    ipm_a = props_a["I_spin"] / props_a["total_mass_g"]
    ipm_b = props_b["I_spin"] / props_b["total_mass_g"]
    checks.append(("stamina tracks I_spin/mass",
                   (a["stamina"] > b["stamina"]) == (ipm_a > ipm_b)))
    # heavier + lower COM -> higher defense
    d_a = props_a["total_mass_g"] * (1 - props_a["com_height_ratio"])
    d_b = props_b["total_mass_g"] * (1 - props_b["com_height_ratio"])
    checks.append(("defense tracks mass*(1-com_h)",
                   (a["defense"] > b["defense"]) == (d_a > d_b)))
    # heavier -> higher weight (trivial but direction-checked)
    checks.append(("weight tracks mass",
                   (a["weight_g"] > b["weight_g"]) ==
                   (props_a["total_mass_g"] > props_b["total_mass_g"])))
    # lower COM ratio -> higher balance
    checks.append(("balance tracks -com_h",
                   (a["balance"] > b["balance"]) ==
                   (props_a["com_height_ratio"] < props_b["com_height_ratio"])))
    ok = different and all(c for _, c in checks)
    return {"pass": ok, "different": different, "checks": checks}


def crit3_pipeline_schema_only(props_a):
    """Every stat computable from precompute.py's existing output schema —
    feed a props dict stripped to exactly that schema and expect success."""
    schema_keys = ("name", "total_mass_g", "I_spin", "com_height_ratio",
                   "r_env", "bit_tip", "n_parts")
    stripped = {k: props_a[k] for k in schema_keys if k in props_a}
    try:
        block = stats_mod.compute_stats(stripped)
        ok = bool(block["stats"])
        return {"pass": ok, "computed": sorted(block["stats"].keys())}
    except stats_mod.StatsError as e:
        return {"pass": False, "why": str(e)}


def crit4_no_bundled_fallback():
    """CLI requires an explicit path; no code path renders a shipped example."""
    import subprocess
    py = sys.executable
    r_nopath = subprocess.run([py, os.path.join(SIM_DIR, "stats.py")],
                              capture_output=True, text=True)
    r_badpath = subprocess.run([py, os.path.join(SIM_DIR, "stats.py"), "/nope/nothing"],
                               capture_output=True, text=True)
    no_default = r_nopath.returncode != 0 and "ERROR" in r_nopath.stderr
    bad_errors = r_badpath.returncode != 0 and "ERROR" in r_badpath.stderr
    # neither run may have produced a stat panel
    no_panel = "═══" not in (r_nopath.stdout + r_badpath.stdout)
    return {"pass": no_default and bad_errors and no_panel,
            "no_default": no_default, "bad_errors": bad_errors, "no_panel": no_panel}


def score(props_a_path, props_b_path):
    with open(props_a_path) as f:
        props_a = json.load(f)
    with open(props_b_path) as f:
        props_b = json.load(f)

    self_tests(props_a)

    r1 = crit1_documented_mapping()
    r2 = crit2_geometry_changes_stats(props_a, props_b)
    r3 = crit3_pipeline_schema_only(props_a)
    r4 = crit4_no_bundled_fallback()
    results = [r1, r2, r3, r4]
    n_pass = sum(1 for r in results if r["pass"])

    w = 56
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print(f"\nSTATS SCORE REPORT")
    print("━" * w)
    print(f"{tag(r1)} 1. Documented mapping      documented={r1['all_documented']} "
          f"sources={r1['has_sources']} no_special_casing={r1['no_special_casing']}")
    detail = " ".join(f"{n}:{'ok' if c else 'BAD'}" for n, c in r2["checks"])
    print(f"{tag(r2)} 2. Geometry -> stats       different={r2['different']} {detail}")
    print(f"{tag(r3)} 3. Pipeline schema only    " +
          (f"computed={','.join(r3['computed'])}" if r3["pass"] else r3.get("why", "")))
    print(f"{tag(r4)} 4. No bundled fallback     no_default={r4['no_default']} "
          f"bad_errors={r4['bad_errors']} no_panel={r4['no_panel']}")
    print("━" * w)
    verdict = "PASS" if n_pass == 4 else f"{n_pass}/4 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 4


def main():
    parser = argparse.ArgumentParser(description="Score Unit 4 stats gate")
    parser.add_argument("--props-a", default="props.json")
    parser.add_argument("--props-b", default="props_ref_b.json")
    args = parser.parse_args()
    ok = score(args.props_a, args.props_b)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
